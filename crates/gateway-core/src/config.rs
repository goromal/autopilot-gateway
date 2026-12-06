//! Startup configuration (SPEC.md, Configuration). Every number a decision
//! depends on lives here; the binary fills it from its config file.

use serde::{Deserialize, Serialize};

/// Who may publish contingency routes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RouteSource {
    Any,
    ContingencyManagerOnly,
}

/// How the autopilot's DataFlash stream is divided into files. The stream is
/// open whenever the link is up (unless `off`): ArduPilot's MAVLink log
/// backend fails the arming check while no stream is open, drops anything
/// written before the stream starts, and with `LOG_DISARMED 0` writes nothing
/// while disarmed, so an open stream costs nothing on the ground.
/// `while_armed` restarts the stream (and so the file) `log_rotate_delay_ms`
/// after each disarm, giving one file per arming session; `always` keeps one
/// file per connection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LogMode {
    WhileArmed,
    Always,
    Off,
}

/// A reserved lease class: a client id and its priority (0 is highest).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct LeaseClass {
    pub client_id: String,
    pub priority: u8,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct GatewayConfig {
    pub link_timeout_ms: u64,
    pub lease_timeout_ms: u64,
    pub command_ack_timeout_ms: u64,
    pub setpoint_rate_max_hz: u64,
    pub state_stale_ms: u64,
    pub heartbeat_period_ms: u64,
    pub route_stale_ms: u64,
    pub slot_items: u16,
    pub route_radius_max_m: f64,
    pub route_alt_min_m: f64,
    pub contingency_speed_mps: f32,
    pub mission_step_timeout_ms: u64,
    pub upload_deadline_ms: u64,
    pub lease_classes: Vec<LeaseClass>,
    pub default_priority: u8,
    pub route_source: RouteSource,
    pub engage_aux_function: u16,
    pub log_mode: LogMode,
    /// ms after a disarm before the stream restarts. ArduPilot keeps logging
    /// for 15 s after a disarm (HAL_LOGGER_ARM_PERSIST); the restart waits
    /// for that tail and its acknowledgements (STOP discards unacknowledged
    /// blocks). Re-arming sooner continues the same file.
    pub log_rotate_delay_ms: u64,
    pub status_period_ms: u64,
    /// Message id → requested rate in Hz, sent on every connect.
    pub stream_rates: Vec<(u32, f32)>,
    /// Autopilot parameters the design relies on (name, expected value).
    pub required_params: Vec<(String, f32)>,
    /// Autopilot MAVLink identity.
    pub autopilot_sysid: u8,
    pub autopilot_compid: u8,
}

impl GatewayConfig {
    pub fn setpoint_spacing_ns(&self) -> u64 {
        1_000_000_000 / self.setpoint_rate_max_hz.max(1)
    }

    /// Lease priority for a client id: its reserved class, else the default.
    pub fn priority_of(&self, client_id: &str) -> u8 {
        self.lease_classes
            .iter()
            .find(|c| c.client_id == client_id)
            .map_or(self.default_priority, |c| c.priority)
    }

    /// The client id of the highest-priority reserved class.
    pub fn contingency_client_id(&self) -> Option<&str> {
        self.lease_classes
            .iter()
            .min_by_key(|c| c.priority)
            .map(|c| c.client_id.as_str())
    }

    /// Most points a route may have (SPEC: `slot_items` − 2).
    pub fn route_points_max(&self) -> usize {
        usize::from(self.slot_items.saturating_sub(2))
    }
}

impl Default for GatewayConfig {
    fn default() -> Self {
        Self {
            link_timeout_ms: 1500,
            lease_timeout_ms: 500,
            command_ack_timeout_ms: 1500,
            setpoint_rate_max_hz: 100,
            state_stale_ms: 1500,
            heartbeat_period_ms: 1000,
            route_stale_ms: 10_000,
            slot_items: 32,
            route_radius_max_m: 2000.0,
            route_alt_min_m: 5.0,
            contingency_speed_mps: 5.0,
            mission_step_timeout_ms: 500,
            upload_deadline_ms: 3000,
            lease_classes: vec![
                LeaseClass { client_id: "contingency_manager".into(), priority: 0 },
                LeaseClass { client_id: "mission_executive".into(), priority: 1 },
            ],
            default_priority: 2,
            route_source: RouteSource::ContingencyManagerOnly,
            engage_aux_function: 109,
            log_mode: LogMode::WhileArmed,
            log_rotate_delay_ms: 20_000,
            status_period_ms: 500,
            stream_rates: vec![
                (crate::mav::MSG_LOCAL_POSITION_NED, 50.0),
                (crate::mav::MSG_ATTITUDE_QUATERNION, 50.0),
                (crate::mav::MSG_HEARTBEAT, 1.0),
                (crate::mav::MSG_SYS_STATUS, 2.0),
                (crate::mav::MSG_GPS_RAW_INT, 5.0),
                (crate::mav::MSG_EXTENDED_SYS_STATE, 2.0),
                (crate::mav::MSG_GPS_GLOBAL_ORIGIN, 1.0),
                (crate::mav::MSG_INDI_CONTROLLER_STATUS, 5.0),
            ],
            required_params: vec![
                ("FS_GCS_ENABLE".into(), 6.0),
                ("FS_GCS_TIMEOUT".into(), 5.0),
                ("MAV_GCS_SYSID".into(), 245.0),
                ("MAV_GCS_SYSID_HI".into(), 0.0),
            ],
            autopilot_sysid: 1,
            autopilot_compid: 1,
        }
    }
}

static INSTALLED: std::sync::OnceLock<GatewayConfig> = std::sync::OnceLock::new();

/// Install the configuration the runtime's `GatewayMachine::default()` uses.
/// Call once in `main`, before the copper application is built.
/// Returns false if a configuration was already installed.
pub fn install(cfg: GatewayConfig) -> bool {
    INSTALLED.set(cfg).is_ok()
}

/// The installed configuration, or the spec defaults when none was installed
/// (tests and replay tools construct the machine with `new` instead).
pub fn installed() -> GatewayConfig {
    INSTALLED.get().cloned().unwrap_or_default()
}
