//! Payloads crossing the deterministic seam. Inbound events are decoded by
//! the transports; outbound effects are encoded by them. Every type derives
//! the copper payload set so cycles and batches are logged and replayable.

use bincode::{Decode, Encode};
use cu29::prelude::Reflect;
use serde::{Deserialize, Serialize};

#[derive(Default, Debug, Clone, Copy, PartialEq, Encode, Decode, Serialize, Deserialize, Reflect)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }
    pub fn is_finite(&self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
}

/// A flat-output setpoint (NED, EKF origin).
#[derive(Default, Debug, Clone, Copy, PartialEq, Encode, Decode, Serialize, Deserialize, Reflect)]
pub struct Flat {
    pub p: Vec3,
    pub v: Vec3,
    pub a: Vec3,
    pub j: Vec3,
    pub s: Vec3,
    pub yaw: f64,
    pub yaw_rate: f64,
    pub yaw_accel: f64,
}

impl Flat {
    pub fn is_finite(&self) -> bool {
        self.p.is_finite()
            && self.v.is_finite()
            && self.a.is_finite()
            && self.j.is_finite()
            && self.s.is_finite()
            && self.yaw.is_finite()
            && self.yaw_rate.is_finite()
            && self.yaw_accel.is_finite()
    }
}

/// One waypoint-protocol mission item (`MISSION_ITEM_INT` fields).
#[derive(Default, Debug, Clone, Copy, PartialEq, Encode, Decode, Serialize, Deserialize, Reflect)]
pub struct MissionItem {
    pub seq: u16,
    pub frame: u8,
    pub command: u16,
    pub p1: f32,
    pub p2: f32,
    pub p3: f32,
    pub p4: f32,
    pub x: i32,
    pub y: i32,
    pub z: f32,
}

/// Client command kinds (I5).
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq, Encode, Decode, Serialize, Deserialize, Reflect)]
pub enum CommandKind {
    #[default]
    Arm,
    Disarm,
    SetMode,
    Takeoff,
    EngageCustom,
    DisengageCustom,
    ExecuteContingency,
}

/// What a GCS frame relayed to the autopilot did (I12), for status only.
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq, Encode, Decode, Serialize, Deserialize, Reflect)]
pub enum GcsAction {
    #[default]
    Command,
    SetMode,
    RcOverride,
    MissionUpload,
    ClaimedGatewaySysid,
}

/// Everything that can drive a decision, in arrival order within a cycle.
#[derive(Default, Debug, Clone, PartialEq, Encode, Decode, Serialize, Deserialize, Reflect)]
pub enum Inbound {
    #[default]
    Nothing,
    // --- autopilot (system/component already checked by the transport) ---
    Heartbeat { custom_mode: u32, base_mode: u8 },
    ExtendedSysState { landed_state: u8 },
    CommandAck { command: u16, result: u8 },
    ControllerStatus { last_seq: u32, age_ms: u16, flags: u8 },
    LocalPosition { time_boot_ms: u32, p: Vec3, v: Vec3 },
    /// Attitude quaternion (w, x, y, z) and body rates (FRD, rad/s).
    Attitude { q: [f32; 4], w: [f32; 3] },
    Gps { fix_type: u8, satellites: u8 },
    Battery { voltage_v: f32, remaining_pct: i8 },
    StatusText { severity: u8, text: String },
    GlobalOrigin { lat_e7: i32, lon_e7: i32, alt_mm: i32 },
    ParamValue { name: String, value: f32 },
    MissionRequest { seq: u16 },
    MissionItemRead(MissionItem),
    MissionAck { result: u8 },
    LinkError { reason: String },
    // --- ground station (observed, relayed outside the cycle) ---
    Gcs { action: GcsAction },
    // --- transport statistics, once per second ---
    LogStats { blocks_written: u64, gaps: u64, dropped: u64 },
    // --- ROS 2 clients ---
    AcquireControl { req_id: u64, client_id: String },
    ReleaseControl { req_id: u64, lease_id: u64 },
    Command { req_id: u64, lease_id: u64, kind: CommandKind, mode: String, altitude_m: f32 },
    FlatSetpoint { lease_id: u64, flat: Flat },
    Keepalive { lease_id: u64 },
    ContingencyRoute { client_id: String, frame_id: String, points: Vec<Vec3> },
}

/// Result of a client command (I5).
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq, Encode, Decode, Serialize, Deserialize, Reflect)]
pub enum CommandResult {
    #[default]
    Accepted,
    Rejected,
    Denied,
    Busy,
    Timeout,
    LinkLost,
    LeaseLost,
    Preempted,
    Invalid,
    Guarded,
}

#[derive(Default, Debug, Clone, PartialEq, Encode, Decode, Serialize, Deserialize, Reflect)]
pub struct VehicleState {
    pub link_up: bool,
    pub armed: bool,
    pub custom_mode: u32,
    pub landed_state: u8,
    pub custom_controller_active: bool,
    pub p: Vec3,
    pub v: Vec3,
    pub q: [f32; 4],
    /// Body rates, FRD, rad/s.
    pub w: [f32; 3],
    pub gps_fix: u8,
    pub battery_v: f32,
    pub battery_pct: i8,
    pub autopilot_time_boot_ms: u32,
}

#[derive(Default, Debug, Clone, PartialEq, Encode, Decode, Serialize, Deserialize, Reflect)]
pub struct GatewayStatus {
    pub state: String,
    pub lease_holder: String,
    pub lease_priority: u8,
    pub pending_command: String,
    pub drops: Vec<(String, u64)>,
    pub gcs_actions: u64,
    pub params_ok: bool,
    pub log_active: bool,
    pub log_blocks_written: u64,
    pub log_gaps: u64,
}

#[derive(Default, Debug, Clone, PartialEq, Encode, Decode, Serialize, Deserialize, Reflect)]
pub struct ContingencyStatus {
    pub active_slot: String,
    pub active_route_age_ms: u64,
    pub active_points: u32,
    pub upload_state: String,
    pub last_error: String,
    pub heartbeat_sending: bool,
    pub heartbeat_reason: String,
    pub autopilot_in_contingency: bool,
}

/// Every effect of a cycle, in decision order.
#[derive(Default, Debug, Clone, PartialEq, Encode, Decode, Serialize, Deserialize, Reflect)]
pub enum Outbound {
    #[default]
    Nothing,
    // --- to the autopilot ---
    CommandLong { command: u16, params: [f32; 7] },
    FlatSetpoint { seq: u32, time_usec: u64, flat: Flat },
    Heartbeat,
    ParamRequest { name: String },
    MissionCount { count: u16 },
    MissionWritePartial { start: u16, end: u16 },
    MissionItem(MissionItem),
    MissionRead { seq: u16 },
    /// Start or stop streaming the DataFlash log (the transport sends
    /// REMOTE_LOG_BLOCK_STATUS START/STOP and opens or closes the file).
    LogControl { start: bool },
    /// The vehicle armed or disarmed (as observed while the link is up; a
    /// link loss counts as disarmed). The transport starts a new link-log
    /// file and opens or closes the flight-session record.
    ArmingEdge { armed: bool },
    // --- to ROS 2 clients ---
    AcquireReply { req_id: u64, granted: bool, lease_id: u64, priority: u8, holder: String, reason: String },
    ReleaseReply { req_id: u64, released: bool, reason: String },
    CommandReply { req_id: u64, result: CommandResult, mav_result: u8, reason: String },
    VehicleState(VehicleState),
    StatusText { severity: u8, text: String },
    GatewayStatus(GatewayStatus),
    ContingencyStatus(ContingencyStatus),
}
