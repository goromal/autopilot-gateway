//! Translation between MAVLink frames and the decision core's events and
//! effects. Pure functions: the link threads call them, the tests drive them.

use gateway_core::types::{GcsAction, Inbound, MissionItem, Outbound, Vec3};
use mavlink_core::{MAVLinkMessageRaw, Message};
use num_traits::{FromPrimitive, ToPrimitive};

use crate::dialect::*;

pub const MSG_REMOTE_LOG_DATA_BLOCK: u32 = 184;
/// `MAV_REMOTE_LOG_DATA_BLOCK_COMMANDS`: start and stop streaming.
pub const REMOTE_LOG_START: u32 = 2_147_483_646;
pub const REMOTE_LOG_STOP: u32 = 2_147_483_645;
pub const REMOTE_LOG_BLOCK_LEN: usize = 200;

/// MAVLink identity of the gateway and of the autopilot it serves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ids {
    pub gateway_sysid: u8,
    pub gateway_compid: u8,
    pub autopilot_sysid: u8,
    pub autopilot_compid: u8,
}

impl Ids {
    fn is_autopilot(&self, frame: &MAVLinkMessageRaw) -> bool {
        frame.system_id() == u32::from(self.autopilot_sysid) && frame.component_id() == self.autopilot_compid
    }

    /// A reply addressed to another system (a GCS's command or mission
    /// exchange) must not enter the gateway's own exchanges.
    fn for_us(&self, target_system: u8) -> bool {
        target_system == 0 || target_system == self.gateway_sysid
    }
}

pub fn parse(frame: &MAVLinkMessageRaw) -> Option<MavMessage> {
    MavMessage::parse(frame.version(), frame.message_id(), frame.payload()).ok()
}

/// One DataFlash block (`REMOTE_LOG_DATA_BLOCK`). Decoded by hand: the
/// generated type declares `seqno` as an enum of the two command values, so
/// it cannot hold an ordinary block number.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LogBlock {
    pub seqno: u32,
    pub data: [u8; REMOTE_LOG_BLOCK_LEN],
}

pub fn log_block(frame: &MAVLinkMessageRaw) -> Option<LogBlock> {
    if frame.message_id() != MSG_REMOTE_LOG_DATA_BLOCK {
        return None;
    }
    // Wire order: seqno u32, target_system u8, target_component u8,
    // data[200]. MAVLink 2 truncates trailing zero bytes; restore them.
    let mut payload = [0u8; 4 + 2 + REMOTE_LOG_BLOCK_LEN];
    let raw = frame.payload();
    let n = raw.len().min(payload.len());
    payload[..n].copy_from_slice(&raw[..n]);
    let seqno = u32::from_le_bytes(payload[0..4].try_into().ok()?);
    let mut data = [0u8; REMOTE_LOG_BLOCK_LEN];
    data.copy_from_slice(&payload[6..]);
    Some(LogBlock { seqno, data })
}

fn vec3(x: f32, y: f32, z: f32) -> Vec3 {
    Vec3::new(f64::from(x), f64::from(y), f64::from(z))
}

fn mission_item(m: &MISSION_ITEM_INT_DATA) -> MissionItem {
    MissionItem {
        seq: m.seq,
        frame: m.frame.to_u8().unwrap_or(u8::MAX),
        command: m.command.to_u16().unwrap_or(u16::MAX),
        p1: m.param1,
        p2: m.param2,
        p3: m.param3,
        p4: m.param4,
        x: m.x,
        y: m.y,
        z: m.z,
    }
}

/// The decision input carried by an autopilot frame, if any (I1, I17).
/// Frames from any other system or component never update vehicle state.
/// Deprecated messages are still decoded: peers may send them.
#[allow(deprecated)]
pub fn decode(ids: &Ids, frame: &MAVLinkMessageRaw, msg: &MavMessage) -> Option<Inbound> {
    if !ids.is_autopilot(frame) {
        return None;
    }
    let mission = MavMissionType::MAV_MISSION_TYPE_MISSION;
    Some(match msg {
        MavMessage::HEARTBEAT(m) => Inbound::Heartbeat { custom_mode: m.custom_mode, base_mode: m.base_mode.bits() },
        MavMessage::EXTENDED_SYS_STATE(m) => {
            Inbound::ExtendedSysState { landed_state: m.landed_state.to_u8().unwrap_or(0) }
        }
        MavMessage::COMMAND_ACK(m) if ids.for_us(m.target_system) => Inbound::CommandAck {
            command: m.command.to_u16().unwrap_or(u16::MAX),
            result: m.result.to_u8().unwrap_or(u8::MAX),
        },
        MavMessage::INDI_CONTROLLER_STATUS(m) => Inbound::ControllerStatus {
            last_seq: m.last_setpoint_seq,
            age_ms: m.setpoint_age_ms,
            flags: m.flags.bits(),
        },
        MavMessage::LOCAL_POSITION_NED(m) => Inbound::LocalPosition {
            time_boot_ms: m.time_boot_ms,
            p: vec3(m.x, m.y, m.z),
            v: vec3(m.vx, m.vy, m.vz),
        },
        MavMessage::ATTITUDE_QUATERNION(m) => {
            Inbound::Attitude { q: [m.q1, m.q2, m.q3, m.q4], w: [m.rollspeed, m.pitchspeed, m.yawspeed] }
        }
        MavMessage::GPS_RAW_INT(m) => {
            Inbound::Gps { fix_type: m.fix_type.to_u8().unwrap_or(0), satellites: m.satellites_visible }
        }
        MavMessage::SYS_STATUS(m) => Inbound::Battery {
            voltage_v: if m.voltage_battery == u16::MAX { f32::NAN } else { f32::from(m.voltage_battery) / 1000.0 },
            remaining_pct: m.battery_remaining,
        },
        MavMessage::STATUSTEXT(m) => Inbound::StatusText {
            severity: m.severity.to_u8().unwrap_or(u8::MAX),
            text: m.text.to_str().unwrap_or_default().to_string(),
        },
        MavMessage::GPS_GLOBAL_ORIGIN(m) => {
            Inbound::GlobalOrigin { lat_e7: m.latitude, lon_e7: m.longitude, alt_mm: m.altitude }
        }
        MavMessage::PARAM_VALUE(m) => Inbound::ParamValue {
            name: m.param_id.to_str().unwrap_or_default().to_string(),
            value: m.param_value,
        },
        MavMessage::MISSION_REQUEST_INT(m) if ids.for_us(m.target_system) && m.mission_type == mission => {
            Inbound::MissionRequest { seq: m.seq }
        }
        MavMessage::MISSION_REQUEST(m) if ids.for_us(m.target_system) && m.mission_type == mission => {
            Inbound::MissionRequest { seq: m.seq }
        }
        MavMessage::MISSION_ITEM_INT(m) if ids.for_us(m.target_system) && m.mission_type == mission => {
            Inbound::MissionItemRead(mission_item(m))
        }
        MavMessage::MISSION_ACK(m) if ids.for_us(m.target_system) && m.mission_type == mission => {
            Inbound::MissionAck { result: m.mavtype.to_u8().unwrap_or(u8::MAX) }
        }
        _ => return None,
    })
}

/// What a frame from the GCS does to the vehicle, reported for status (I12).
/// `None` for everything that only reads.
#[allow(deprecated)]
pub fn gcs_action(ids: &Ids, frame: &MAVLinkMessageRaw, msg: Option<&MavMessage>) -> Option<GcsAction> {
    if frame.system_id() == u32::from(ids.gateway_sysid) {
        return Some(GcsAction::ClaimedGatewaySysid);
    }
    let mission = MavMissionType::MAV_MISSION_TYPE_MISSION;
    match msg? {
        MavMessage::COMMAND_LONG(m) if m.command == MavCmd::MAV_CMD_DO_SET_MODE => Some(GcsAction::SetMode),
        MavMessage::COMMAND_INT(m) if m.command == MavCmd::MAV_CMD_DO_SET_MODE => Some(GcsAction::SetMode),
        MavMessage::COMMAND_LONG(_) | MavMessage::COMMAND_INT(_) => Some(GcsAction::Command),
        MavMessage::SET_MODE(_) => Some(GcsAction::SetMode),
        MavMessage::RC_CHANNELS_OVERRIDE(_) | MavMessage::MANUAL_CONTROL(_) => Some(GcsAction::RcOverride),
        MavMessage::MISSION_COUNT(m) if m.mission_type == mission => Some(GcsAction::MissionUpload),
        MavMessage::MISSION_WRITE_PARTIAL_LIST(m) if m.mission_type == mission => Some(GcsAction::MissionUpload),
        MavMessage::MISSION_CLEAR_ALL(m) if m.mission_type == mission => Some(GcsAction::MissionUpload),
        _ => None,
    }
}

fn f32x3(v: &Vec3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

/// The MAVLink frame for an autopilot-bound effect (I2, I8, I17). `None` for
/// effects addressed to ROS 2 clients or the log writers.
pub fn encode(ids: &Ids, out: &Outbound) -> Option<MavMessage> {
    let (ts, tc) = (ids.autopilot_sysid, ids.autopilot_compid);
    let mission = MavMissionType::MAV_MISSION_TYPE_MISSION;
    Some(match out {
        Outbound::CommandLong { command, params } => MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            param1: params[0],
            param2: params[1],
            param3: params[2],
            param4: params[3],
            param5: params[4],
            param6: params[5],
            param7: params[6],
            command: MavCmd::from_u16(*command)?,
            target_system: ts,
            target_component: tc,
            confirmation: 0,
        }),
        Outbound::FlatSetpoint { seq, time_usec, flat } => MavMessage::FLAT_SETPOINT(FLAT_SETPOINT_DATA {
            time_usec: *time_usec,
            seq: *seq,
            p: f32x3(&flat.p),
            v: f32x3(&flat.v),
            a: f32x3(&flat.a),
            j: f32x3(&flat.j),
            s: f32x3(&flat.s),
            yaw: flat.yaw as f32,
            yaw_rate: flat.yaw_rate as f32,
            yaw_accel: flat.yaw_accel as f32,
            target_system: ts,
            target_component: tc,
        }),
        Outbound::Heartbeat => MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: 0,
            mavtype: MavType::MAV_TYPE_ONBOARD_CONTROLLER,
            autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
            base_mode: MavModeFlag::empty(),
            system_status: MavState::MAV_STATE_ACTIVE,
            mavlink_version: 3,
        }),
        Outbound::ParamRequest { name } => MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
            param_index: -1,
            target_system: ts,
            target_component: tc,
            param_id: name.as_str().into(),
        }),
        Outbound::MissionCount { count } => MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
            count: *count,
            target_system: ts,
            target_component: tc,
            mission_type: mission,
        }),
        Outbound::MissionWritePartial { start, end } => {
            MavMessage::MISSION_WRITE_PARTIAL_LIST(MISSION_WRITE_PARTIAL_LIST_DATA {
                start_index: i16::try_from(*start).ok()?,
                end_index: i16::try_from(*end).ok()?,
                target_system: ts,
                target_component: tc,
                mission_type: mission,
            })
        }
        Outbound::MissionItem(item) => MavMessage::MISSION_ITEM_INT(MISSION_ITEM_INT_DATA {
            param1: item.p1,
            param2: item.p2,
            param3: item.p3,
            param4: item.p4,
            x: item.x,
            y: item.y,
            z: item.z,
            seq: item.seq,
            command: MavCmd::from_u16(item.command)?,
            target_system: ts,
            target_component: tc,
            frame: MavFrame::from_u8(item.frame)?,
            current: 0,
            autocontinue: 1,
            mission_type: mission,
        }),
        Outbound::MissionRead { seq } => MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
            seq: *seq,
            target_system: ts,
            target_component: tc,
            mission_type: mission,
        }),
        _ => return None,
    })
}

/// `REMOTE_LOG_BLOCK_STATUS`: start or stop streaming, or acknowledge a block.
pub fn log_status(ids: &Ids, seqno: u32, ack: bool) -> MavMessage {
    MavMessage::REMOTE_LOG_BLOCK_STATUS(REMOTE_LOG_BLOCK_STATUS_DATA {
        seqno,
        target_system: ids.autopilot_sysid,
        target_component: ids.autopilot_compid,
        status: if ack {
            MavRemoteLogDataBlockStatuses::MAV_REMOTE_LOG_DATA_BLOCK_ACK
        } else {
            MavRemoteLogDataBlockStatuses::MAV_REMOTE_LOG_DATA_BLOCK_NACK
        },
    })
}

pub fn timesync_request(now_ns: i64) -> MavMessage {
    MavMessage::TIMESYNC(TIMESYNC_DATA { tc1: 0, ts1: now_ns })
}

#[cfg(test)]
mod tests {
    use super::*;
    use gateway_core::types::Flat;
    use mavlink_core::{MavHeader, MavlinkReader, MavlinkVersion};

    const IDS: Ids = Ids { gateway_sysid: 245, gateway_compid: 191, autopilot_sysid: 1, autopilot_compid: 1 };

    fn frame(sysid: u8, compid: u8, msg: &MavMessage) -> MAVLinkMessageRaw {
        let mut buf = Vec::new();
        let header = MavHeader { system_id: sysid.into(), component_id: compid, sequence: 0 };
        mavlink_core::write_versioned_msg(&mut buf, MavlinkVersion::V2, header, msg).unwrap();
        MavlinkReader::new(&buf[..]).read_any_raw_message::<MavMessage>().unwrap()
    }

    fn round_trip(out: &Outbound) -> MavMessage {
        let msg = encode(&IDS, out).expect("autopilot-bound");
        parse(&frame(245, 191, &msg)).unwrap()
    }

    #[test]
    fn heartbeat_from_the_autopilot_only() {
        let hb = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: 4,
            base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED | MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            ..Default::default()
        });
        let f = frame(1, 1, &hb);
        assert_eq!(decode(&IDS, &f, &parse(&f).unwrap()), Some(Inbound::Heartbeat { custom_mode: 4, base_mode: 129 }));
        let other = frame(1, 2, &hb);
        assert_eq!(decode(&IDS, &other, &parse(&other).unwrap()), None);
    }

    #[test]
    fn acks_addressed_to_a_gcs_are_ignored() {
        let ack = |target_system| {
            MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
                command: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                result: MavResult::MAV_RESULT_ACCEPTED,
                target_system,
                ..Default::default()
            })
        };
        let ours = frame(1, 1, &ack(245));
        assert_eq!(
            decode(&IDS, &ours, &parse(&ours).unwrap()),
            Some(Inbound::CommandAck { command: 400, result: 0 })
        );
        let theirs = frame(1, 1, &ack(255));
        assert_eq!(decode(&IDS, &theirs, &parse(&theirs).unwrap()), None);
    }

    #[test]
    fn flat_setpoint_encodes_every_field() {
        let flat = Flat {
            p: Vec3::new(1.0, 2.0, -3.0),
            v: Vec3::new(0.1, 0.2, 0.3),
            a: Vec3::new(0.0, 0.5, 0.0),
            j: Vec3::new(0.0, 0.0, 0.25),
            s: Vec3::new(0.125, 0.0, 0.0),
            yaw: 0.5,
            yaw_rate: 0.25,
            yaw_accel: -0.5,
        };
        let MavMessage::FLAT_SETPOINT(m) = round_trip(&Outbound::FlatSetpoint { seq: 7, time_usec: 123, flat }) else {
            panic!("not a FLAT_SETPOINT")
        };
        assert_eq!((m.seq, m.time_usec, m.target_system, m.target_component), (7, 123, 1, 1));
        assert_eq!((m.p, m.v, m.a, m.j, m.s), ([1.0, 2.0, -3.0], [0.1, 0.2, 0.3], [0.0, 0.5, 0.0], [0.0, 0.0, 0.25], [0.125, 0.0, 0.0]));
        assert_eq!((m.yaw, m.yaw_rate, m.yaw_accel), (0.5, 0.25, -0.5));
    }

    #[test]
    fn mission_item_round_trips() {
        let item = MissionItem { seq: 5, frame: 0, command: 16, p1: 1.0, x: -353632621, y: 1491652374, z: 20.0, ..Default::default() };
        let MavMessage::MISSION_ITEM_INT(m) = round_trip(&Outbound::MissionItem(item)) else { panic!() };
        let back = frame(1, 1, &MavMessage::MISSION_ITEM_INT(MISSION_ITEM_INT_DATA { target_system: 245, ..m }));
        assert_eq!(decode(&IDS, &back, &parse(&back).unwrap()), Some(Inbound::MissionItemRead(item)));
    }

    #[test]
    fn command_long_rejects_unknown_ids() {
        assert!(encode(&IDS, &Outbound::CommandLong { command: 400, params: [1.0; 7] }).is_some());
        assert!(encode(&IDS, &Outbound::CommandLong { command: 65535, params: [0.0; 7] }).is_none());
    }

    #[test]
    fn log_blocks_decode_by_hand_including_truncated_payloads() {
        // Build the frame by hand: the generated type cannot carry a block number.
        let mut payload = vec![0u8; 206];
        payload[0..4].copy_from_slice(&7u32.to_le_bytes());
        payload[4] = 245;
        payload[5] = 191;
        payload[6] = 0xA5;
        payload[7] = 0x95; // trailing zeros are truncated by MAVLink 2
        let len = 8;
        let mut buf = vec![0xFD, len as u8, 0, 0, 0, 1, 1, 184, 0, 0];
        buf.extend_from_slice(&payload[..len]);
        let crc = mavlink_core::calculate_crc(&buf[1..], MavMessage::extra_crc(MSG_REMOTE_LOG_DATA_BLOCK));
        buf.extend_from_slice(&crc.to_le_bytes());
        let f = MavlinkReader::new(&buf[..]).read_any_raw_message::<MavMessage>().unwrap();
        let block = log_block(&f).unwrap();
        assert_eq!(block.seqno, 7);
        assert_eq!(&block.data[..3], &[0xA5, 0x95, 0]);
        assert!(block.data[2..].iter().all(|b| *b == 0));
    }

    #[test]
    #[allow(deprecated)]
    fn gcs_frames_that_command_are_observed() {
        let ids = IDS;
        let mode = frame(255, 190, &MavMessage::SET_MODE(SET_MODE_DATA::default()));
        assert_eq!(gcs_action(&ids, &mode, parse(&mode).as_ref()), Some(GcsAction::SetMode));
        let hb = frame(255, 190, &MavMessage::HEARTBEAT(HEARTBEAT_DATA::default()));
        assert_eq!(gcs_action(&ids, &hb, parse(&hb).as_ref()), None);
        let spoof = frame(245, 190, &MavMessage::HEARTBEAT(HEARTBEAT_DATA::default()));
        assert_eq!(gcs_action(&ids, &spoof, parse(&spoof).as_ref()), Some(GcsAction::ClaimedGatewaySysid));
    }
}
