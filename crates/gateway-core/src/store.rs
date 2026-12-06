//! GatewayStore: everything the decision logic remembers between cycles.
//! Pure queries (`&self`) decide; small mutations (`&mut self`) apply.

use std::collections::BTreeMap;

use msrs_core::store::Store;

use crate::config::{GatewayConfig, LogMode};
use crate::geo::Origin;
use crate::guards::Observed;
use crate::mav::*;
use crate::route::Uploader;
use crate::types::{ContingencyStatus, GatewayStatus, VehicleState};

const MS: u64 = 1_000_000;

#[derive(Debug, Clone, PartialEq)]
pub struct Lease {
    pub id: u64,
    pub client_id: String,
    pub priority: u8,
    pub last_ns: u64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Pending {
    pub req_id: u64,
    pub command: u16,
    pub sent_ns: u64,
}

/// How many preempted lease ids are remembered so their late requests are
/// answered `preempted` rather than `denied`.
const PREEMPTED_MEMORY: usize = 8;

pub struct GatewayStore {
    pub cfg: GatewayConfig,
    pub now_ns: u64,
    // --- autopilot observations ---
    pub last_heartbeat_ns: Option<u64>,
    pub last_ext_state_ns: Option<u64>,
    pub last_controller_ns: Option<u64>,
    pub controller_flags: u8,
    pub last_setpoint_seq_echo: u32,
    pub vehicle: VehicleState,
    pub vehicle_changed: bool,
    pub origin: Option<Origin>,
    pub params: BTreeMap<String, f32>,
    // --- lease and commands ---
    next_lease_id: u64,
    pub lease: Option<Lease>,
    pub preempted: Vec<u64>,
    pub pending: Option<Pending>,
    /// Why S3 is being left (its exit action answers the pending command).
    pub exit_reason: &'static str,
    // --- setpoints ---
    pub last_forward_ns: Option<u64>,
    pub setpoint_seq: u32,
    pub drops: BTreeMap<String, u64>,
    // --- heartbeat, logging, status ---
    pub last_heartbeat_sent_ns: Option<u64>,
    pub log_active: bool,
    /// The open stream has carried an arming session (rule LG).
    pub log_session_armed: bool,
    pub log_disarmed_since_ns: Option<u64>,
    /// Armed state at the last link-log roll (arming edges).
    pub link_log_armed: bool,
    pub log_blocks_written: u64,
    pub log_gaps: u64,
    pub gcs_actions: u64,
    pub last_status_ns: Option<u64>,
    pub status_dirty: bool,
    pub uploader: Uploader,
    pub last_route_error: String,
}

impl Store for GatewayStore {}

impl GatewayStore {
    pub fn new(cfg: GatewayConfig) -> Self {
        Self {
            cfg,
            now_ns: 0,
            last_heartbeat_ns: None,
            last_ext_state_ns: None,
            last_controller_ns: None,
            controller_flags: 0,
            last_setpoint_seq_echo: 0,
            vehicle: VehicleState::default(),
            vehicle_changed: false,
            origin: None,
            params: BTreeMap::new(),
            next_lease_id: 1,
            lease: None,
            preempted: Vec::new(),
            pending: None,
            exit_reason: "lease_lost",
            last_forward_ns: None,
            setpoint_seq: 0,
            drops: BTreeMap::new(),
            last_heartbeat_sent_ns: None,
            log_active: false,
            log_session_armed: false,
            log_disarmed_since_ns: None,
            link_log_armed: false,
            log_blocks_written: 0,
            log_gaps: 0,
            gcs_actions: 0,
            last_status_ns: None,
            status_dirty: true,
            uploader: Uploader::default(),
            last_route_error: String::new(),
        }
    }

    // ---------------------------------------------------------------- queries

    fn age_ok(&self, t: Option<u64>, limit_ms: u64) -> bool {
        t.is_some_and(|t| self.now_ns.saturating_sub(t) < limit_ms * MS)
    }

    pub fn link_up(&self) -> bool {
        self.age_ok(self.last_heartbeat_ns, self.cfg.link_timeout_ms)
    }

    /// HEARTBEAT and EXTENDED_SYS_STATE both within `state_stale`.
    pub fn state_fresh(&self) -> bool {
        self.age_ok(self.last_heartbeat_ns, self.cfg.state_stale_ms)
            && self.age_ok(self.last_ext_state_ns, self.cfg.state_stale_ms)
    }

    pub fn landed(&self) -> bool {
        self.state_fresh() && self.vehicle.landed_state == LANDED_STATE_ON_GROUND
    }

    pub fn airborne(&self) -> bool {
        self.state_fresh() && self.vehicle.landed_state != LANDED_STATE_ON_GROUND
    }

    /// For the heartbeat rule: airborne, or landed state unknown while armed.
    pub fn airborne_or_unknown(&self) -> bool {
        if self.state_fresh() {
            self.vehicle.landed_state != LANDED_STATE_ON_GROUND
        } else {
            self.vehicle.armed
        }
    }

    pub fn controller_engaged(&self) -> bool {
        self.age_ok(self.last_controller_ns, self.cfg.state_stale_ms) && self.controller_flags & INDI_ENGAGED != 0
    }

    pub fn params_ok(&self) -> bool {
        self.cfg
            .required_params
            .iter()
            .all(|(name, want)| self.params.get(name).is_some_and(|got| (got - want).abs() < 1e-3))
    }

    pub fn route_fresh(&self) -> bool {
        self.uploader
            .active_age_ns(self.now_ns)
            .is_some_and(|age| age < self.cfg.route_stale_ms * MS)
    }

    pub fn observed(&self) -> Observed {
        Observed {
            fresh: self.state_fresh(),
            armed: self.vehicle.armed,
            landed: self.landed(),
            airborne: self.airborne(),
            custom_mode: self.vehicle.custom_mode,
            params_ok: self.params_ok(),
            route_fresh: self.route_fresh(),
            route_verified: self.uploader.active.is_some(),
        }
    }

    /// Rule HB: whether the mission-computer heartbeat may be sent, and why
    /// not when it may not.
    pub fn heartbeat_allowed(&self) -> (bool, &'static str) {
        if !self.link_up() {
            return (false, "link_down");
        }
        if !self.airborne_or_unknown() {
            return (true, "sending");
        }
        match self.uploader.active_age_ns(self.now_ns) {
            None => (false, "no_route"),
            Some(age) if age >= self.cfg.route_stale_ms * MS => (false, "route_stale"),
            Some(_) => (true, "sending"),
        }
    }

    /// Rule LG: the stream is open whenever the link is up.
    pub fn want_log(&self) -> bool {
        self.link_up() && self.cfg.log_mode != LogMode::Off
    }

    pub fn holds(&self, lease_id: u64) -> bool {
        self.lease.as_ref().is_some_and(|l| l.id == lease_id)
    }

    pub fn setpoint_rate_ok(&self) -> bool {
        self.last_forward_ns
            .is_none_or(|t| self.now_ns.saturating_sub(t) >= self.cfg.setpoint_spacing_ns())
    }

    pub fn gateway_status(&self, state: &str) -> GatewayStatus {
        GatewayStatus {
            state: state.to_string(),
            lease_holder: self.lease.as_ref().map(|l| l.client_id.clone()).unwrap_or_default(),
            lease_priority: self.lease.as_ref().map_or(0, |l| l.priority),
            pending_command: self.pending.as_ref().map(|p| p.command.to_string()).unwrap_or_default(),
            drops: self.drops.iter().map(|(k, v)| (k.clone(), *v)).collect(),
            gcs_actions: self.gcs_actions,
            params_ok: self.params_ok(),
            log_active: self.log_active,
            log_blocks_written: self.log_blocks_written,
            log_gaps: self.log_gaps,
        }
    }

    pub fn contingency_status(&self) -> ContingencyStatus {
        let (sending, reason) = self.heartbeat_allowed();
        let u = &self.uploader;
        ContingencyStatus {
            active_slot: u.active.as_ref().map(|a| a.slot.name().to_string()).unwrap_or_default(),
            active_route_age_ms: u.active_age_ns(self.now_ns).map_or(0, |a| a / MS),
            active_points: u.active.as_ref().map_or(0, |a| a.points as u32),
            upload_state: if u.paused_auto && u.queued.is_some() { "paused_auto".into() } else { u.state.name().into() },
            last_error: if self.last_route_error.is_empty() { u.last_error.clone() } else { self.last_route_error.clone() },
            heartbeat_sending: sending,
            heartbeat_reason: reason.to_string(),
            autopilot_in_contingency: self.link_up() && flies_mission(self.vehicle.custom_mode),
        }
    }

    // -------------------------------------------------------------- mutations

    pub fn count_drop(&mut self, reason: &str) {
        *self.drops.entry(reason.to_string()).or_insert(0) += 1;
    }

    pub fn grant_lease(&mut self, client_id: &str) -> Lease {
        let lease = Lease {
            id: self.next_lease_id,
            client_id: client_id.to_string(),
            priority: self.cfg.priority_of(client_id),
            last_ns: self.now_ns,
        };
        self.next_lease_id += 1;
        self.lease = Some(lease.clone());
        self.status_dirty = true;
        lease
    }

    pub fn remember_preempted(&mut self, lease_id: u64) {
        self.preempted.push(lease_id);
        if self.preempted.len() > PREEMPTED_MEMORY {
            self.preempted.remove(0);
        }
    }

    pub fn renew(&mut self) {
        if let Some(l) = self.lease.as_mut() {
            l.last_ns = self.now_ns;
        }
    }
}
