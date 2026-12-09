//! The gateway machine (SPEC.md, Behavior and Ordering and time).
//!
//! Lease states S1 Disconnected, S2 Connected = {S2a Uncontrolled,
//! S3 Controlled} are a statig machine. The upload region U, the heartbeat
//! rule HB and the logging rule LG run alongside it in the store. One step
//! consumes one recorded `Cycle`:
//!   1. ignore the cycle if time went backwards;
//!   2. events in arrival order;
//!   3. time rules: link (T2), lease (T6), ack (T9), upload, LG, HB;
//!   4. state and status publications.

use msrs_core::{Effects, FsmSpec, Trigger};
use msrs_transport::Cycle;
use statig::blocking::InitializedStateMachine;
use statig::prelude::*;

use crate::config::{GatewayConfig, LogMode};
use crate::geo::Origin;
use crate::guards;
use crate::mav::*;
use crate::route::{self, Route};
use crate::store::{GatewayStore, Pending};
use crate::types::{CommandKind, CommandResult, Flat, GcsAction, Inbound, Outbound};

const MS: u64 = 1_000_000;

/// Context the statig handlers act on: the store and the cycle's effects.
pub struct Ctx {
    pub store: GatewayStore,
    pub out: Vec<Outbound>,
}

impl Ctx {
    fn reply_command(&mut self, req_id: u64, result: CommandResult, mav_result: u8, reason: &str) {
        self.out.push(Outbound::CommandReply { req_id, result, mav_result, reason: reason.to_string() });
    }

    fn deny(&mut self, req_id: u64, lease_id: u64) {
        if self.store.preempted.contains(&lease_id) {
            self.reply_command(req_id, CommandResult::Preempted, 0, "preempted");
        } else {
            self.reply_command(req_id, CommandResult::Denied, 0, "denied");
        }
    }
}

/// Lease-machine events.
#[derive(Debug, Clone)]
pub enum Ev {
    Heartbeat,
    Acquire { req_id: u64, client_id: String },
    Release { req_id: u64, lease_id: u64 },
    Command { req_id: u64, lease_id: u64, kind: CommandKind, mode: String, altitude_m: f32 },
    Setpoint { lease_id: u64, flat: Flat },
    Keepalive { lease_id: u64 },
    Ack { command: u16, result: u8 },
    LinkTimeout,
    LeaseTimeout,
    AckTimeout,
}

#[derive(Default)]
pub struct Lease;

#[state_machine(initial = "State::disconnected()", state(derive(Debug)))]
impl Lease {
    /// S1: no autopilot heartbeat.
    #[state]
    fn disconnected(context: &mut Ctx, event: &Ev) -> Outcome<State> {
        match event {
            Ev::Heartbeat => Transition(State::uncontrolled()),
            Ev::Acquire { req_id, .. } => {
                context.out.push(acquire_refused(*req_id, "link_down", ""));
                Handled
            }
            Ev::Command { req_id, .. } => {
                context.reply_command(*req_id, CommandResult::Rejected, 0, "link_down");
                Handled
            }
            Ev::Release { req_id, .. } => {
                context.out.push(release_reply(*req_id, false, "no_lease"));
                Handled
            }
            Ev::Setpoint { .. } => {
                context.store.count_drop("link_down");
                Handled
            }
            _ => Handled,
        }
    }

    /// S2: heartbeat fresh. Entry requests the telemetry streams and the
    /// parameters the design relies on.
    #[superstate(entry_action = "enter_connected")]
    fn connected(context: &mut Ctx, event: &Ev) -> Outcome<State> {
        match event {
            Ev::LinkTimeout => {
                context.store.exit_reason = "link_lost";
                Transition(State::disconnected())
            }
            _ => Handled,
        }
    }

    #[action]
    fn enter_connected(context: &mut Ctx) {
        let cfg = &context.store.cfg;
        for &(msg_id, hz) in &cfg.stream_rates {
            let interval_us = if hz > 0.0 { 1e6 / hz } else { -1.0 };
            context.out.push(Outbound::CommandLong {
                command: CMD_SET_MESSAGE_INTERVAL,
                params: [msg_id as f32, interval_us, 0.0, 0.0, 0.0, 0.0, 0.0],
            });
        }
        for (name, _) in &cfg.required_params {
            context.out.push(Outbound::ParamRequest { name: name.clone() });
        }
        context.store.status_dirty = true;
    }

    /// S2a: link up, no lease.
    #[state(superstate = "connected")]
    fn uncontrolled(context: &mut Ctx, event: &Ev) -> Outcome<State> {
        match event {
            Ev::Acquire { req_id, client_id } => {
                let lease = context.store.grant_lease(client_id);
                context.out.push(Outbound::AcquireReply {
                    req_id: *req_id,
                    granted: true,
                    lease_id: lease.id,
                    priority: lease.priority,
                    holder: lease.client_id,
                    reason: String::new(),
                });
                Transition(State::controlled())
            }
            Ev::Command { req_id, lease_id, .. } => {
                if context.store.preempted.contains(lease_id) {
                    context.reply_command(*req_id, CommandResult::Preempted, 0, "preempted");
                } else {
                    context.reply_command(*req_id, CommandResult::Denied, 0, "no_lease");
                }
                Handled
            }
            Ev::Release { req_id, .. } => {
                context.out.push(release_reply(*req_id, false, "no_lease"));
                Handled
            }
            Ev::Setpoint { .. } => {
                context.store.count_drop("no_lease");
                Handled
            }
            Ev::Keepalive { .. } => {
                context.store.count_drop("keepalive_no_lease");
                Handled
            }
            _ => Super,
        }
    }

    /// S3: one valid lease. Exit answers the pending command and clears the
    /// lease.
    #[state(superstate = "connected", exit_action = "exit_controlled")]
    fn controlled(context: &mut Ctx, event: &Ev) -> Outcome<State> {
        match event {
            Ev::Acquire { req_id, client_id } => {
                acquire_while_held(context, *req_id, client_id);
                Handled
            }
            Ev::Release { req_id, lease_id } => {
                if context.store.holds(*lease_id) {
                    context.out.push(release_reply(*req_id, true, ""));
                    context.store.exit_reason = "lease_lost";
                    Transition(State::uncontrolled())
                } else {
                    context.out.push(release_reply(*req_id, false, "not_holder"));
                    Handled
                }
            }
            Ev::Command { req_id, lease_id, kind, mode, altitude_m } => {
                command(context, *req_id, *lease_id, *kind, mode, *altitude_m);
                Handled
            }
            Ev::Setpoint { lease_id, flat } => {
                setpoint(context, *lease_id, flat);
                Handled
            }
            Ev::Keepalive { lease_id } => {
                if context.store.holds(*lease_id) {
                    context.store.renew();
                } else {
                    context.store.count_drop("keepalive_wrong_lease");
                }
                Handled
            }
            Ev::Ack { command, result } => {
                if context.store.pending.as_ref().is_some_and(|p| p.command == *command) {
                    let pending = context.store.pending.take().expect("checked");
                    let outcome = if *result == MAV_RESULT_ACCEPTED { CommandResult::Accepted } else { CommandResult::Rejected };
                    context.reply_command(pending.req_id, outcome, *result, "");
                    context.store.status_dirty = true;
                } else {
                    context.store.count_drop("unexpected_ack");
                }
                Handled
            }
            Ev::AckTimeout => {
                if let Some(pending) = context.store.pending.take() {
                    context.reply_command(pending.req_id, CommandResult::Timeout, 0, "timeout");
                    context.store.status_dirty = true;
                }
                Handled
            }
            Ev::LeaseTimeout => {
                context.store.exit_reason = "lease_expired";
                Transition(State::uncontrolled())
            }
            _ => Super,
        }
    }

    #[action]
    fn exit_controlled(context: &mut Ctx) {
        let reason = context.store.exit_reason;
        if let Some(pending) = context.store.pending.take() {
            let result = if reason == "link_lost" { CommandResult::LinkLost } else { CommandResult::LeaseLost };
            context.reply_command(pending.req_id, result, 0, reason);
        }
        context.store.lease = None;
        context.store.last_forward_ns = None;
        context.store.status_dirty = true;
    }
}

fn acquire_refused(req_id: u64, reason: &str, holder: &str) -> Outbound {
    Outbound::AcquireReply {
        req_id,
        granted: false,
        lease_id: 0,
        priority: 0,
        holder: holder.to_string(),
        reason: reason.to_string(),
    }
}

fn release_reply(req_id: u64, released: bool, reason: &str) -> Outbound {
    Outbound::ReleaseReply { req_id, released, reason: reason.to_string() }
}

/// T4 / T4p: a strictly higher class preempts the holder.
fn acquire_while_held(context: &mut Ctx, req_id: u64, client_id: &str) {
    let store = &mut context.store;
    let holder = store.lease.clone().expect("S3 has a lease");
    if store.cfg.priority_of(client_id) >= holder.priority {
        context.out.push(acquire_refused(req_id, "held", &holder.client_id));
        return;
    }
    if let Some(pending) = store.pending.take() {
        context.out.push(Outbound::CommandReply {
            req_id: pending.req_id,
            result: CommandResult::Preempted,
            mav_result: 0,
            reason: "preempted".into(),
        });
    }
    store.remember_preempted(holder.id);
    store.last_forward_ns = None;
    let lease = store.grant_lease(client_id);
    context.out.push(Outbound::AcquireReply {
        req_id,
        granted: true,
        lease_id: lease.id,
        priority: lease.priority,
        holder: lease.client_id,
        reason: String::new(),
    });
}

/// T7 with the rejection order of SPEC.md: lease, busy, fields, table G.
fn command(context: &mut Ctx, req_id: u64, lease_id: u64, kind: CommandKind, mode: &str, altitude_m: f32) {
    if !context.store.holds(lease_id) {
        context.deny(req_id, lease_id);
        return;
    }
    context.store.renew();
    if context.store.pending.is_some() {
        context.reply_command(req_id, CommandResult::Busy, 0, "busy");
        return;
    }
    let copter_mode = CopterMode::from_name(mode);
    let fields_ok = match kind {
        CommandKind::SetMode => copter_mode.is_some(),
        CommandKind::Takeoff => (0.5..=100.0).contains(&altitude_m),
        _ => true,
    };
    if !fields_ok {
        context.reply_command(req_id, CommandResult::Invalid, 0, "invalid");
        return;
    }
    if let Err(reason) = guards::check(kind, copter_mode, &context.store.observed()) {
        context.reply_command(req_id, CommandResult::Guarded, 0, reason);
        return;
    }
    let aux = f32::from(context.store.cfg.engage_aux_function);
    let (command, params) = match kind {
        CommandKind::Arm => (CMD_COMPONENT_ARM_DISARM, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        CommandKind::Disarm => (CMD_COMPONENT_ARM_DISARM, [0.0; 7]),
        CommandKind::SetMode => {
            let m = copter_mode.expect("validated") as u32 as f32;
            (CMD_DO_SET_MODE, [MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, m, 0.0, 0.0, 0.0, 0.0, 0.0])
        }
        CommandKind::Takeoff => (CMD_NAV_TAKEOFF, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, altitude_m]),
        CommandKind::EngageCustom => (CMD_DO_AUX_FUNCTION, [aux, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        CommandKind::DisengageCustom => (CMD_DO_AUX_FUNCTION, [aux, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        CommandKind::ExecuteContingency => (CMD_DO_LAND_START, [0.0; 7]),
    };
    context.out.push(Outbound::CommandLong { command, params });
    context.store.pending = Some(Pending { req_id, command, sent_ns: context.store.now_ns });
    context.store.status_dirty = true;
}

/// T10 with the drop order of SPEC.md.
fn setpoint(context: &mut Ctx, lease_id: u64, flat: &Flat) {
    let store = &mut context.store;
    if !store.holds(lease_id) {
        store.count_drop("wrong_lease");
        return;
    }
    store.renew();
    if !flat.is_finite() {
        store.count_drop("non_finite");
        return;
    }
    let flying = store.vehicle.armed && store.airborne() && store.vehicle.custom_mode == MODE_GUIDED;
    if !flying {
        store.count_drop("not_flying");
        return;
    }
    if !store.controller_engaged() {
        store.count_drop("not_engaged");
        return;
    }
    if !store.setpoint_rate_ok() {
        store.count_drop("rate_limited");
        return;
    }
    store.setpoint_seq = store.setpoint_seq.wrapping_add(1);
    store.last_forward_ns = Some(store.now_ns);
    context.out.push(Outbound::FlatSetpoint { seq: store.setpoint_seq, time_usec: store.now_ns / 1000, flat: *flat });
}

/// The FsmSpec seam: one recorded `Cycle` in, every effect out.
pub struct GatewayMachine {
    sm: InitializedStateMachine<Lease>,
    ctx: Ctx,
    last_now_ns: Option<u64>,
}

impl GatewayMachine {
    pub fn new(cfg: GatewayConfig) -> Self {
        let mut ctx = Ctx { store: GatewayStore::new(cfg), out: Vec::new() };
        let sm = Lease.uninitialized_state_machine().init_with_context(&mut ctx);
        Self { sm, ctx, last_now_ns: None }
    }

    pub fn store(&self) -> &GatewayStore {
        &self.ctx.store
    }

    pub fn state_name(&self) -> &'static str {
        match self.sm.state() {
            State::Disconnected {} => "disconnected",
            State::Uncontrolled {} => "uncontrolled",
            State::Controlled {} => "controlled",
        }
    }

    fn dispatch(&mut self, ev: Ev) {
        self.sm.handle_with_context(&ev, &mut self.ctx);
    }

    fn connected(&self) -> bool {
        !matches!(self.sm.state(), State::Disconnected {})
    }

    fn controlled(&self) -> bool {
        matches!(self.sm.state(), State::Controlled {})
    }

    fn event(&mut self, inbound: &Inbound) {
        let now = self.ctx.store.now_ns;
        match inbound {
            Inbound::Nothing => {}
            Inbound::Heartbeat { custom_mode, base_mode } => {
                let s = &mut self.ctx.store;
                s.last_heartbeat_ns = Some(now);
                s.vehicle.armed = base_mode & MAV_MODE_FLAG_SAFETY_ARMED != 0;
                s.vehicle.custom_mode = *custom_mode;
                s.vehicle_changed = true;
                self.dispatch(Ev::Heartbeat);
            }
            Inbound::ExtendedSysState { landed_state } => {
                let s = &mut self.ctx.store;
                s.last_ext_state_ns = Some(now);
                s.vehicle.landed_state = *landed_state;
                s.vehicle_changed = true;
            }
            // Acks of the gateway's own stream-rate requests (sent on connect,
            // outside any client command) need no decision.
            Inbound::CommandAck { command, .. } if *command == CMD_SET_MESSAGE_INTERVAL => {}
            Inbound::CommandAck { command, result } => {
                if self.controlled() {
                    self.dispatch(Ev::Ack { command: *command, result: *result });
                } else {
                    self.ctx.store.count_drop("unexpected_ack");
                }
            }
            Inbound::ControllerStatus { last_seq, flags, .. } => {
                let s = &mut self.ctx.store;
                s.last_controller_ns = Some(now);
                s.controller_flags = *flags;
                s.last_setpoint_seq_echo = *last_seq;
                s.vehicle_changed = true;
            }
            Inbound::LocalPosition { time_boot_ms, p, v } => {
                let veh = &mut self.ctx.store.vehicle;
                veh.autopilot_time_boot_ms = *time_boot_ms;
                veh.p = *p;
                veh.v = *v;
                self.ctx.store.vehicle_changed = true;
            }
            Inbound::Attitude { q, w } => {
                self.ctx.store.vehicle.q = *q;
                self.ctx.store.vehicle.w = *w;
                self.ctx.store.vehicle_changed = true;
            }
            Inbound::Gps { fix_type, .. } => {
                self.ctx.store.vehicle.gps_fix = *fix_type;
                self.ctx.store.vehicle_changed = true;
            }
            Inbound::Battery { voltage_v, remaining_pct } => {
                self.ctx.store.vehicle.battery_v = *voltage_v;
                self.ctx.store.vehicle.battery_pct = *remaining_pct;
                self.ctx.store.vehicle_changed = true;
            }
            Inbound::StatusText { severity, text } => {
                self.ctx.out.push(Outbound::StatusText { severity: *severity, text: text.clone() });
            }
            Inbound::GlobalOrigin { lat_e7, lon_e7, alt_mm } => {
                self.ctx.store.origin = Some(Origin::from_e7(*lat_e7, *lon_e7, *alt_mm));
            }
            Inbound::ParamValue { name, value } => {
                self.ctx.store.params.insert(name.clone(), *value);
                self.ctx.store.status_dirty = true;
            }
            Inbound::MissionRequest { seq } => {
                let Ctx { store, out } = &mut self.ctx;
                store.uploader.on_request(&store.cfg, now, *seq, out);
            }
            Inbound::MissionItemRead(item) => {
                let Ctx { store, out } = &mut self.ctx;
                store.uploader.on_item_read(&store.cfg, now, *item, out);
            }
            Inbound::MissionAck { result } => {
                let Ctx { store, out } = &mut self.ctx;
                store.uploader.on_ack(&store.cfg, now, *result, out);
            }
            Inbound::LinkError { .. } => {
                self.ctx.store.last_heartbeat_ns = None;
                if self.connected() {
                    self.dispatch(Ev::LinkTimeout);
                }
            }
            Inbound::Gcs { action } => {
                self.ctx.store.gcs_actions += 1;
                if *action == GcsAction::MissionUpload {
                    self.ctx.store.uploader.mission_overwritten();
                }
                self.ctx.store.status_dirty = true;
            }
            Inbound::LogStats { blocks_written, gaps, .. } => {
                self.ctx.store.log_blocks_written = *blocks_written;
                self.ctx.store.log_gaps = *gaps;
            }
            Inbound::AcquireControl { req_id, client_id } => {
                self.dispatch(Ev::Acquire { req_id: *req_id, client_id: client_id.clone() });
            }
            Inbound::ReleaseControl { req_id, lease_id } => {
                self.dispatch(Ev::Release { req_id: *req_id, lease_id: *lease_id });
            }
            Inbound::Command { req_id, lease_id, kind, mode, altitude_m } => {
                self.dispatch(Ev::Command {
                    req_id: *req_id,
                    lease_id: *lease_id,
                    kind: *kind,
                    mode: mode.clone(),
                    altitude_m: *altitude_m,
                });
            }
            Inbound::FlatSetpoint { lease_id, flat } => {
                self.dispatch(Ev::Setpoint { lease_id: *lease_id, flat: *flat });
            }
            Inbound::Keepalive { lease_id } => {
                self.dispatch(Ev::Keepalive { lease_id: *lease_id });
            }
            Inbound::ContingencyRoute { client_id, frame_id, points } => {
                let s = &mut self.ctx.store;
                match route::validate(&s.cfg, client_id, frame_id, points, s.origin) {
                    Ok(()) => {
                        s.last_route_error.clear();
                        s.uploader.offer(Route { points: points.clone(), received_ns: now });
                    }
                    Err(reason) => s.last_route_error = reason.to_string(),
                }
                s.status_dirty = true;
            }
        }
    }

    fn time_rules(&mut self) {
        let now = self.ctx.store.now_ns;
        // T2: link timeout (inclusive deadline).
        if self.connected() && !self.ctx.store.link_up() {
            self.dispatch(Ev::LinkTimeout);
        }
        // T6: lease timeout.
        if let Some(lease) = &self.ctx.store.lease {
            if now.saturating_sub(lease.last_ns) >= self.ctx.store.cfg.lease_timeout_ms * MS {
                self.dispatch(Ev::LeaseTimeout);
            }
        }
        // T9: command acknowledgement timeout.
        if let Some(pending) = &self.ctx.store.pending {
            if now.saturating_sub(pending.sent_ns) >= self.ctx.store.cfg.command_ack_timeout_ms * MS {
                self.dispatch(Ev::AckTimeout);
            }
        }
        // Upload region U.
        {
            let Ctx { store, out } = &mut self.ctx;
            let link_up = store.link_up();
            let in_auto = link_up && flies_mission(store.vehicle.custom_mode);
            let before = store.uploader.state.clone();
            let origin = store.origin;
            store.uploader.tick(&store.cfg, now, link_up, in_auto, origin, out);
            if store.uploader.state != before {
                store.status_dirty = true;
            }
        }
        // LG: logging edges.
        self.logging(now);
        // HB: the mission-computer heartbeat.
        let (allowed, _) = self.ctx.store.heartbeat_allowed();
        let period = self.ctx.store.cfg.heartbeat_period_ms * MS;
        let due = self.ctx.store.last_heartbeat_sent_ns.is_none_or(|t| now.saturating_sub(t) >= period);
        if allowed && due {
            self.ctx.out.push(Outbound::Heartbeat);
            self.ctx.store.last_heartbeat_sent_ns = Some(now);
        }
    }

    fn publications(&mut self) {
        let now = self.ctx.store.now_ns;
        let state = self.state_name();
        let s = &mut self.ctx.store;
        if s.vehicle_changed {
            s.vehicle.link_up = s.link_up();
            s.vehicle.custom_controller_active = s.controller_engaged();
            self.ctx.out.push(Outbound::VehicleState(s.vehicle.clone()));
            s.vehicle_changed = false;
        }
        let periodic = s.last_status_ns.is_none_or(|t| now.saturating_sub(t) >= s.cfg.status_period_ms * MS);
        if periodic || s.status_dirty {
            self.ctx.out.push(Outbound::GatewayStatus(s.gateway_status(state)));
            self.ctx.out.push(Outbound::ContingencyStatus(s.contingency_status()));
            s.last_status_ns = Some(now);
            s.status_dirty = false;
        }
    }

    /// One cycle: events in arrival order, then time rules, then
    /// publications. Returns every effect in decision order.
    pub fn cycle(&mut self, cycle: &Cycle<Inbound>) -> Vec<Outbound> {
        if self.last_now_ns.is_some_and(|t| cycle.now_ns < t) {
            self.ctx.store.count_drop("clock_backwards");
            return Vec::new();
        }
        self.last_now_ns = Some(cycle.now_ns);
        self.ctx.store.now_ns = cycle.now_ns;
        for inbound in &cycle.events {
            self.event(inbound);
        }
        self.time_rules();
        self.publications();
        std::mem::take(&mut self.ctx.out)
    }
}

impl Default for GatewayMachine {
    fn default() -> Self {
        Self::new(crate::config::installed())
    }
}

impl GatewayMachine {
    /// Rule LG: open the stream while the link is up; with `while_armed`,
    /// restart it `log_rotate_delay_ms` after each disarm so every arming
    /// session gets its own file. Every arming edge is reported (link log,
    /// flight-session record).
    fn logging(&mut self, now: u64) {
        let Ctx { store, out } = &mut self.ctx;
        let want = store.want_log();
        let armed = store.link_up() && store.vehicle.armed;
        if want != store.log_active {
            store.log_active = want;
            store.log_session_armed = false;
            store.log_disarmed_since_ns = None;
            out.push(Outbound::LogControl { start: want });
            store.status_dirty = true;
        } else if want && store.cfg.log_mode == LogMode::WhileArmed {
            if armed {
                store.log_session_armed = true;
                store.log_disarmed_since_ns = None;
            } else if store.log_session_armed {
                let since = *store.log_disarmed_since_ns.get_or_insert(now);
                if now.saturating_sub(since) >= store.cfg.log_rotate_delay_ms * MS {
                    store.log_session_armed = false;
                    store.log_disarmed_since_ns = None;
                    out.push(Outbound::LogControl { start: false });
                    out.push(Outbound::LogControl { start: true });
                }
            }
        }
        if armed != store.link_log_armed {
            store.link_log_armed = armed;
            out.push(Outbound::ArmingEdge { armed });
        }
    }
}

impl FsmSpec for GatewayMachine {
    type In = Cycle<Inbound>;
    type Out = Outbound;

    fn step(&mut self, trigger: &Trigger<'_, Self::In>, effects: &mut Effects<Self::Out>) {
        if let Some(cycle) = trigger.message() {
            for out in self.cycle(cycle) {
                effects.emit(out);
            }
        }
    }
}
