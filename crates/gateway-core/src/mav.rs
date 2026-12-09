//! MAVLink identifiers the decision logic uses. The transport owns the wire
//! encoding; the core only names commands, modes and message ids.

pub const MSG_HEARTBEAT: u32 = 0;
pub const MSG_SYS_STATUS: u32 = 1;
pub const MSG_GPS_RAW_INT: u32 = 24;
pub const MSG_ATTITUDE_QUATERNION: u32 = 31;
pub const MSG_LOCAL_POSITION_NED: u32 = 32;
pub const MSG_GPS_GLOBAL_ORIGIN: u32 = 49;
pub const MSG_EXTENDED_SYS_STATE: u32 = 245;
pub const MSG_INDI_CONTROLLER_STATUS: u32 = 42601;

pub const CMD_NAV_WAYPOINT: u16 = 16;
pub const CMD_NAV_LAND: u16 = 21;
pub const CMD_NAV_TAKEOFF: u16 = 22;
pub const CMD_DO_SET_MODE: u16 = 176;
pub const CMD_DO_JUMP: u16 = 177;
pub const CMD_DO_CHANGE_SPEED: u16 = 178;
pub const CMD_DO_LAND_START: u16 = 189;
pub const CMD_DO_AUX_FUNCTION: u16 = 218;
pub const CMD_COMPONENT_ARM_DISARM: u16 = 400;
pub const CMD_SET_MESSAGE_INTERVAL: u16 = 511;

pub const MAV_RESULT_ACCEPTED: u8 = 0;
pub const MAV_MISSION_ACCEPTED: u8 = 0;
pub const MAV_MODE_FLAG_CUSTOM_MODE_ENABLED: f32 = 1.0;
pub const MAV_MODE_FLAG_SAFETY_ARMED: u8 = 128;

pub const FRAME_GLOBAL: u8 = 0;
pub const FRAME_MISSION: u8 = 2;

/// MAV_LANDED_STATE
pub const LANDED_STATE_ON_GROUND: u8 = 1;

/// INDI_CONTROLLER_STATUS_FLAGS
pub const INDI_ENGAGED: u8 = 1;

/// ArduCopter custom modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CopterMode {
    Stabilize = 0,
    AltHold = 2,
    Auto = 3,
    Guided = 4,
    Loiter = 5,
    Rtl = 6,
    Land = 9,
    /// AUTO flying the landing sequence after a `DO_LAND_START` jump (the
    /// GCS failsafe and `EXECUTE_CONTINGENCY`).
    AutoRtl = 27,
}

impl CopterMode {
    pub fn from_name(name: &str) -> Option<Self> {
        Some(match name.to_ascii_uppercase().as_str() {
            "STABILIZE" => Self::Stabilize,
            "ALT_HOLD" => Self::AltHold,
            "AUTO" => Self::Auto,
            "GUIDED" => Self::Guided,
            "LOITER" => Self::Loiter,
            "RTL" => Self::Rtl,
            "LAND" => Self::Land,
            _ => return None,
        })
    }
}

pub const MODE_AUTO: u32 = CopterMode::Auto as u32;
pub const MODE_AUTO_RTL: u32 = CopterMode::AutoRtl as u32;

/// The autopilot is executing the mission: AUTO, or AUTO_RTL flying the
/// landing sequence.
pub fn flies_mission(custom_mode: u32) -> bool {
    custom_mode == MODE_AUTO || custom_mode == MODE_AUTO_RTL
}
pub const MODE_GUIDED: u32 = CopterMode::Guided as u32;
