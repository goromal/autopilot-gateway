//! ROS 2 side of the transport (I3–I7, I9–I11, I15, I16): one node with the
//! lease and command services, the setpoint, keepalive and route
//! subscriptions, and the state and status publishers. Service requests wait
//! here, keyed by a request id, until the cycle emits their reply.

use std::collections::HashMap;
use std::time::Duration;

use crossbeam_channel::{Receiver, Sender, TryRecvError};
use futures::{FutureExt, Stream, StreamExt};
use gateway_core::types::{CommandKind, CommandResult, Flat, Inbound, Outbound, Vec3};
use r2r::autopilot_gateway_interfaces::{msg, srv};
use r2r::geometry_msgs::msg::{Point, Pose, PoseStamped, Quaternion, Transform, TransformStamped, Vector3};
use r2r::std_msgs::msg::Header;
use r2r::tf2_msgs::msg::TFMessage;
use r2r::{QosProfile, ServiceRequest};

use crate::frames;

/// Frames of the standard pose and TF outputs (REP 103: `map` is ENU at the
/// EKF origin, `base_link` is the FLU body).
const WORLD_FRAME: &str = "map";
const BODY_FRAME: &str = "base_link";

const SPIN: Duration = Duration::from_millis(1);

enum Pending {
    Acquire(ServiceRequest<srv::AcquireControl::Service>),
    Release(ServiceRequest<srv::ReleaseControl::Service>),
    Command(ServiceRequest<srv::Command::Service>),
}

pub struct RosSettings {
    pub namespace: String,
    pub node_name: String,
}

fn v3(v: &Vector3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

fn vector3(v: &Vec3) -> Vector3 {
    Vector3 { x: v.x, y: v.y, z: v.z }
}

fn command_kind(kind: u8) -> Option<CommandKind> {
    use srv::Command::Request as K;
    [
        (K::ARM as u8, CommandKind::Arm),
        (K::DISARM as u8, CommandKind::Disarm),
        (K::SET_MODE as u8, CommandKind::SetMode),
        (K::TAKEOFF as u8, CommandKind::Takeoff),
        (K::ENGAGE_CUSTOM as u8, CommandKind::EngageCustom),
        (K::DISENGAGE_CUSTOM as u8, CommandKind::DisengageCustom),
        (K::EXECUTE_CONTINGENCY as u8, CommandKind::ExecuteContingency),
    ]
    .into_iter()
    .find_map(|(k, c)| (k == kind).then_some(c))
}

fn command_result(r: CommandResult) -> u8 {
    use srv::Command::Response as R;
    match r {
        CommandResult::Accepted => R::ACCEPTED as u8,
        CommandResult::Rejected => R::REJECTED as u8,
        CommandResult::Denied => R::DENIED as u8,
        CommandResult::Busy => R::BUSY as u8,
        CommandResult::Timeout => R::TIMEOUT as u8,
        CommandResult::LinkLost => R::LINK_LOST as u8,
        CommandResult::LeaseLost => R::LEASE_LOST as u8,
        CommandResult::Preempted => R::PREEMPTED as u8,
        CommandResult::Invalid => R::INVALID as u8,
        CommandResult::Guarded => R::GUARDED as u8,
    }
}

/// Every message a stream has ready, without waiting.
fn drain<S: Stream + Unpin>(stream: &mut S) -> impl Iterator<Item = S::Item> + '_ {
    std::iter::from_fn(move || stream.next().now_or_never().flatten())
}

pub fn run(settings: RosSettings, to_cycle: Sender<Inbound>, from_cycle: Receiver<Outbound>) -> Result<(), String> {
    let e = |e: r2r::Error| e.to_string();
    let ctx = r2r::Context::create().map_err(e)?;
    let mut node = r2r::Node::create(ctx, &settings.node_name, &settings.namespace).map_err(e)?;
    let clock = r2r::Clock::create(r2r::ClockType::RosTime).map_err(e)?;

    let reliable1 = QosProfile::default().reliable().keep_last(1);
    let best_effort1 = QosProfile::default().best_effort().keep_last(1);

    let mut acquire = node.create_service::<srv::AcquireControl::Service>("acquire_control", QosProfile::services_default()).map_err(e)?;
    let mut release = node.create_service::<srv::ReleaseControl::Service>("release_control", QosProfile::services_default()).map_err(e)?;
    let mut command = node.create_service::<srv::Command::Service>("command", QosProfile::services_default()).map_err(e)?;
    let mut setpoints = node.subscribe::<msg::FlatSetpoint>("flat_setpoint", best_effort1.clone()).map_err(e)?;
    let mut keepalives = node.subscribe::<msg::Keepalive>("keepalive", best_effort1).map_err(e)?;
    let mut routes = node.subscribe::<msg::ContingencyRoute>("contingency_route", reliable1.clone()).map_err(e)?;

    let mut out = Publishers {
        vehicle_state: node.create_publisher("vehicle_state", reliable1.clone()).map_err(e)?,
        // The same state in standard types for generic tools (Foxglove,
        // RViz, rosbag consumers).
        pose: node.create_publisher("pose", reliable1.clone()).map_err(e)?,
        tf: node.create_publisher("/tf", QosProfile::default().reliable().keep_last(100)).map_err(e)?,
        status_text: node.create_publisher("status_text", QosProfile::default().reliable().keep_last(50)).map_err(e)?,
        gateway_status: node.create_publisher("gateway_status", reliable1.clone()).map_err(e)?,
        contingency_status: node.create_publisher("contingency_status", reliable1).map_err(e)?,
        clock,
    };

    let mut pending: HashMap<u64, Pending> = HashMap::new();
    let mut next_id = 1u64;
    let send = |event: Inbound| to_cycle.send(event).map_err(|_| "cycle disconnected".to_string());

    loop {
        node.spin_once(SPIN);

        for req in drain(&mut acquire) {
            let client_id = req.message.client_id.clone();
            pending.insert(next_id, Pending::Acquire(req));
            send(Inbound::AcquireControl { req_id: next_id, client_id })?;
            next_id += 1;
        }
        for req in drain(&mut release) {
            let lease_id = req.message.lease_id;
            pending.insert(next_id, Pending::Release(req));
            send(Inbound::ReleaseControl { req_id: next_id, lease_id })?;
            next_id += 1;
        }
        for req in drain(&mut command) {
            let m = req.message.clone();
            let Some(kind) = command_kind(m.kind) else {
                let _ = req.respond(srv::Command::Response {
                    result: srv::Command::Response::INVALID as u8,
                    mav_result: 0,
                    reason: format!("unknown kind {}", m.kind),
                });
                continue;
            };
            let event = Inbound::Command { req_id: next_id, lease_id: m.lease_id, kind, mode: m.mode, altitude_m: m.altitude_m };
            pending.insert(next_id, Pending::Command(req));
            send(event)?;
            next_id += 1;
        }
        for m in drain(&mut setpoints) {
            let flat = Flat {
                p: v3(&m.p),
                v: v3(&m.v),
                a: v3(&m.a),
                j: v3(&m.j),
                s: v3(&m.s),
                yaw: m.yaw,
                yaw_rate: m.yaw_rate,
                yaw_accel: m.yaw_accel,
            };
            send(Inbound::FlatSetpoint { lease_id: m.lease_id, flat })?;
        }
        for m in drain(&mut keepalives) {
            send(Inbound::Keepalive { lease_id: m.lease_id })?;
        }
        for m in drain(&mut routes) {
            let points = m.path.poses.iter().map(|p| Vec3::new(p.pose.position.x, p.pose.position.y, p.pose.position.z)).collect();
            send(Inbound::ContingencyRoute { client_id: m.client_id, frame_id: m.path.header.frame_id, points })?;
        }

        loop {
            match from_cycle.try_recv() {
                Ok(effect) => out.publish(effect, &mut pending),
                Err(TryRecvError::Empty) => break,
                // The gateway is shutting down: return so the node is
                // destroyed before the process exits.
                Err(TryRecvError::Disconnected) => return Ok(()),
            }
        }
    }
}

struct Publishers {
    vehicle_state: r2r::Publisher<msg::VehicleState>,
    pose: r2r::Publisher<PoseStamped>,
    tf: r2r::Publisher<TFMessage>,
    status_text: r2r::Publisher<msg::StatusText>,
    gateway_status: r2r::Publisher<msg::GatewayStatus>,
    contingency_status: r2r::Publisher<msg::ContingencyStatus>,
    clock: r2r::Clock,
}

impl Publishers {
    /// The vehicle's pose in standard types: `~/pose` and the
    /// `map → base_link` transform on `/tf`.
    fn publish_pose(&self, s: &gateway_core::types::VehicleState, stamp: r2r::builtin_interfaces::msg::Time) -> r2r::Result<()> {
        let [x, y, z] = frames::position_enu([s.p.x, s.p.y, s.p.z]);
        let [qw, qx, qy, qz] = frames::attitude_enu(s.q.map(f64::from));
        let header = Header { stamp, frame_id: WORLD_FRAME.into() };
        let orientation = Quaternion { x: qx, y: qy, z: qz, w: qw };
        self.pose.publish(&PoseStamped {
            header: header.clone(),
            pose: Pose { position: Point { x, y, z }, orientation: orientation.clone() },
        })?;
        self.tf.publish(&TFMessage {
            transforms: vec![TransformStamped {
                header,
                child_frame_id: BODY_FRAME.into(),
                transform: Transform { translation: Vector3 { x, y, z }, rotation: orientation },
            }],
        })
    }

    fn publish(&mut self, out: Outbound, pending: &mut HashMap<u64, Pending>) {
        let (vehicle_state, status_text, gateway_status, contingency_status) =
            (&self.vehicle_state, &self.status_text, &self.gateway_status, &self.contingency_status);
        let result = match out {
            Outbound::AcquireReply { req_id, granted, lease_id, priority, holder, reason } => {
                if let Some(Pending::Acquire(req)) = pending.remove(&req_id) {
                    let _ = req.respond(srv::AcquireControl::Response { granted, lease_id, priority, holder_client_id: holder, reason });
                }
                Ok(())
            }
            Outbound::ReleaseReply { req_id, released, reason } => {
                if let Some(Pending::Release(req)) = pending.remove(&req_id) {
                    let _ = req.respond(srv::ReleaseControl::Response { released, reason });
                }
                Ok(())
            }
            Outbound::CommandReply { req_id, result, mav_result, reason } => {
                if let Some(Pending::Command(req)) = pending.remove(&req_id) {
                    let _ = req.respond(srv::Command::Response { result: command_result(result), mav_result, reason });
                }
                Ok(())
            }
            Outbound::VehicleState(s) => {
                let received_stamp = self.clock.get_now().map(|t| r2r::Clock::to_builtin_time(&t)).unwrap_or_default();
                if s.link_up {
                    if let Err(e) = self.publish_pose(&s, received_stamp.clone()) {
                        eprintln!("ros publish pose: {e}");
                    }
                }
                vehicle_state.publish(&msg::VehicleState {
                    link_up: s.link_up,
                    armed: s.armed,
                    custom_mode: s.custom_mode,
                    landed_state: s.landed_state,
                    custom_controller_active: s.custom_controller_active,
                    position_ned: vector3(&s.p),
                    velocity_ned: vector3(&s.v),
                    attitude_q: s.q.to_vec(),
                    angular_velocity_frd: Vector3 { x: f64::from(s.w[0]), y: f64::from(s.w[1]), z: f64::from(s.w[2]) },
                    gps_fix: s.gps_fix,
                    battery_v: s.battery_v,
                    battery_pct: s.battery_pct,
                    autopilot_time_boot_ms: s.autopilot_time_boot_ms,
                    received_stamp,
                })
            }
            Outbound::StatusText { severity, text } => status_text.publish(&msg::StatusText { severity, text }),
            Outbound::GatewayStatus(s) => {
                let (drop_reasons, drop_counts) = s.drops.into_iter().unzip();
                gateway_status.publish(&msg::GatewayStatus {
                    state: s.state,
                    lease_holder: s.lease_holder,
                    lease_priority: s.lease_priority,
                    pending_command: s.pending_command,
                    drop_reasons,
                    drop_counts,
                    gcs_actions: s.gcs_actions,
                    params_ok: s.params_ok,
                    log_active: s.log_active,
                    log_blocks_written: s.log_blocks_written,
                    log_gaps: s.log_gaps,
                })
            }
            Outbound::ContingencyStatus(s) => contingency_status.publish(&msg::ContingencyStatus {
                active_slot: s.active_slot,
                active_route_age_ms: s.active_route_age_ms,
                active_points: s.active_points,
                upload_state: s.upload_state,
                last_error: s.last_error,
                heartbeat_sending: s.heartbeat_sending,
                heartbeat_reason: s.heartbeat_reason,
                autopilot_in_contingency: s.autopilot_in_contingency,
            }),
            _ => Ok(()),
        };
        if let Err(e) = result {
            eprintln!("ros publish: {e}");
        }
    }
}
