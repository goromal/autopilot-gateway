//! Acceptance scenarios from SPEC.md, run through the pure seam.

use gateway_core::config::{GatewayConfig, LogMode, RouteSource};
use gateway_core::mav::*;
use gateway_core::types::{CommandKind, CommandResult, Flat, Inbound, MissionItem, Outbound, Vec3};
use gateway_core::GatewayMachine;
use msrs_transport::Cycle;

const MS: u64 = 1_000_000;

struct Rig {
    m: GatewayMachine,
    now_ms: u64,
}

impl Rig {
    fn new() -> Self {
        Self::with(GatewayConfig { route_source: RouteSource::Any, ..GatewayConfig::default() })
    }

    fn with(cfg: GatewayConfig) -> Self {
        Self { m: GatewayMachine::new(cfg), now_ms: 1000 }
    }

    fn at(&mut self, now_ms: u64, events: Vec<Inbound>) -> Vec<Outbound> {
        self.now_ms = now_ms;
        self.m.cycle(&Cycle { now_ns: now_ms * MS, events, pending: 0 })
    }

    fn after(&mut self, dt_ms: u64, events: Vec<Inbound>) -> Vec<Outbound> {
        self.at(self.now_ms + dt_ms, events)
    }

    /// Link up, flying in GUIDED with the custom controller engaged, the
    /// required parameters confirmed and the EKF origin known.
    fn flying(&mut self) {
        let mut ev = telemetry(true, false, MODE_GUIDED);
        ev.push(Inbound::ControllerStatus { last_seq: 0, age_ms: 0, flags: INDI_ENGAGED });
        ev.push(Inbound::GlobalOrigin { lat_e7: -353_632_621, lon_e7: 1_491_652_374, alt_mm: 584_000 });
        for (name, value) in GatewayConfig::default().required_params {
            ev.push(Inbound::ParamValue { name, value });
        }
        self.after(5, ev);
    }

    fn keep_alive(&mut self, dt_ms: u64, flying: bool) -> Vec<Outbound> {
        let mut ev = telemetry(true, !flying, MODE_GUIDED);
        if flying {
            ev.push(Inbound::ControllerStatus { last_seq: 0, age_ms: 0, flags: INDI_ENGAGED });
        }
        self.after(dt_ms, ev)
    }

    fn acquire(&mut self, client: &str) -> u64 {
        let out = self.after(5, vec![Inbound::AcquireControl { req_id: 1, client_id: client.into() }]);
        out.iter()
            .find_map(|o| match o {
                Outbound::AcquireReply { granted: true, lease_id, .. } => Some(*lease_id),
                _ => None,
            })
            .expect("lease granted")
    }
}

fn telemetry(armed: bool, landed: bool, mode: u32) -> Vec<Inbound> {
    vec![
        Inbound::Heartbeat { custom_mode: mode, base_mode: if armed { MAV_MODE_FLAG_SAFETY_ARMED } else { 0 } },
        Inbound::ExtendedSysState { landed_state: if landed { LANDED_STATE_ON_GROUND } else { 2 } },
    ]
}

fn replies(out: &[Outbound]) -> Vec<(u64, CommandResult, String)> {
    out.iter()
        .filter_map(|o| match o {
            Outbound::CommandReply { req_id, result, reason, .. } => Some((*req_id, *result, reason.clone())),
            _ => None,
        })
        .collect()
}

fn sent_commands(out: &[Outbound]) -> Vec<u16> {
    out.iter()
        .filter_map(|o| match o {
            Outbound::CommandLong { command, .. } if *command != CMD_SET_MESSAGE_INTERVAL => Some(*command),
            _ => None,
        })
        .collect()
}

fn setpoints(out: &[Outbound]) -> usize {
    out.iter().filter(|o| matches!(o, Outbound::FlatSetpoint { .. })).count()
}

fn heartbeats(out: &[Outbound]) -> usize {
    out.iter().filter(|o| matches!(o, Outbound::Heartbeat)).count()
}

fn flat() -> Flat {
    Flat { p: Vec3::new(0.0, 0.0, -10.0), ..Flat::default() }
}

/// A1/A2: connect on a heartbeat; the link drops exactly at link_timeout, and
/// a heartbeat drained in the deadline cycle keeps it up.
#[test]
fn link_timeout_is_inclusive_and_input_wins() {
    let mut r = Rig::new();
    let out = r.at(0, telemetry(false, true, MODE_GUIDED));
    assert_eq!(r.m.state_name(), "uncontrolled");
    let streams = out.iter().filter(|o| matches!(o, Outbound::CommandLong { command: CMD_SET_MESSAGE_INTERVAL, .. })).count();
    assert_eq!(streams, GatewayConfig::default().stream_rates.len());
    r.at(1495, vec![]);
    assert_eq!(r.m.state_name(), "uncontrolled");
    r.at(1500, vec![]);
    assert_eq!(r.m.state_name(), "disconnected");

    let mut r = Rig::new();
    r.at(0, telemetry(false, true, MODE_GUIDED));
    r.at(1500, telemetry(false, true, MODE_GUIDED));
    assert_eq!(r.m.state_name(), "uncontrolled");
}

/// A3: two acquires in one batch: the first wins, the second is told who holds.
#[test]
fn one_lease_at_a_time() {
    let mut r = Rig::new();
    r.at(0, telemetry(false, true, MODE_GUIDED));
    let out = r.after(5, vec![
        Inbound::AcquireControl { req_id: 1, client_id: "a".into() },
        Inbound::AcquireControl { req_id: 2, client_id: "b".into() },
    ]);
    let grants: Vec<_> = out.iter().filter_map(|o| match o {
        Outbound::AcquireReply { req_id, granted, holder, reason, .. } => Some((*req_id, *granted, holder.clone(), reason.clone())),
        _ => None,
    }).collect();
    assert_eq!(grants, vec![(1, true, "a".into(), "".into()), (2, false, "a".into(), "held".into())]);
}

/// A4/A7: commands and setpoints without the lease send nothing.
#[test]
fn non_holders_are_not_heard() {
    let mut r = Rig::new();
    r.flying();
    let out = r.after(5, vec![
        Inbound::Command { req_id: 9, lease_id: 0, kind: CommandKind::Arm, mode: String::new(), altitude_m: 0.0 },
        Inbound::FlatSetpoint { lease_id: 0, flat: flat() },
    ]);
    assert_eq!(replies(&out), vec![(9, CommandResult::Denied, "no_lease".into())]);
    assert_eq!(setpoints(&out), 0);
    let a = r.acquire("a");
    let out = r.after(5, vec![
        Inbound::Command { req_id: 10, lease_id: a + 100, kind: CommandKind::Arm, mode: String::new(), altitude_m: 0.0 },
        Inbound::FlatSetpoint { lease_id: a + 100, flat: flat() },
    ]);
    assert_eq!(replies(&out)[0].1, CommandResult::Denied);
    assert_eq!(setpoints(&out), 0);
    assert!(sent_commands(&out).is_empty());
}

/// A5: one command at a time; ack, busy and inclusive timeout.
#[test]
fn command_lifecycle() {
    let mut r = Rig::new();
    r.at(0, telemetry(false, true, MODE_GUIDED));
    let a = r.acquire("a");
    let out = r.after(5, vec![
        Inbound::Command { req_id: 1, lease_id: a, kind: CommandKind::Arm, mode: String::new(), altitude_m: 0.0 },
        Inbound::Command { req_id: 2, lease_id: a, kind: CommandKind::Arm, mode: String::new(), altitude_m: 0.0 },
    ]);
    assert_eq!(sent_commands(&out), vec![CMD_COMPONENT_ARM_DISARM]);
    assert_eq!(replies(&out), vec![(2, CommandResult::Busy, "busy".into())]);
    let mut ev = telemetry(false, true, MODE_GUIDED);
    ev.push(Inbound::CommandAck { command: CMD_COMPONENT_ARM_DISARM, result: MAV_RESULT_ACCEPTED });
    let out = r.after(200, ev);
    assert_eq!(replies(&out), vec![(1, CommandResult::Accepted, "".into())]);

    // A command that is never acknowledged times out at exactly 1500 ms.
    let out = r.after(5, vec![Inbound::Command { req_id: 3, lease_id: a, kind: CommandKind::SetMode, mode: "LOITER".into(), altitude_m: 0.0 }]);
    assert_eq!(sent_commands(&out), vec![CMD_DO_SET_MODE]);
    let sent = r.now_ms;
    for t in (sent + 100..sent + 1500).step_by(100) {
        let mut ev = telemetry(false, true, MODE_GUIDED);
        ev.push(Inbound::Keepalive { lease_id: a });
        assert!(replies(&r.at(t, ev)).is_empty());
    }
    let mut ev = telemetry(false, true, MODE_GUIDED);
    ev.push(Inbound::Keepalive { lease_id: a });
    assert_eq!(replies(&r.at(sent + 1500, ev)), vec![(3, CommandResult::Timeout, "timeout".into())]);
}

/// A6: at most one setpoint per 10 ms, in order, none re-sent.
#[test]
fn setpoint_rate_limit() {
    let mut r = Rig::new();
    r.flying();
    let a = r.acquire("streamer");
    let mut forwarded = 0;
    for _ in 0..200 {
        let mut ev = telemetry(true, false, MODE_GUIDED);
        ev.push(Inbound::ControllerStatus { last_seq: 0, age_ms: 0, flags: INDI_ENGAGED });
        ev.push(Inbound::FlatSetpoint { lease_id: a, flat: flat() });
        forwarded += setpoints(&r.after(5, ev));
    }
    assert_eq!(forwarded, 100);
    assert_eq!(r.m.store().drops.get("rate_limited"), Some(&100));
}

/// A8: link loss answers the pending command `link_lost` and revokes the lease.
#[test]
fn link_loss_fails_pending_and_revokes() {
    let mut r = Rig::new();
    r.at(0, telemetry(false, true, MODE_GUIDED));
    let a = r.acquire("a");
    r.after(5, vec![Inbound::Command { req_id: 1, lease_id: a, kind: CommandKind::Arm, mode: String::new(), altitude_m: 0.0 }]);
    let out = r.at(1500, vec![Inbound::Keepalive { lease_id: a }]);
    assert_eq!(r.m.state_name(), "disconnected");
    assert_eq!(replies(&out), vec![(1, CommandResult::LinkLost, "link_lost".into())]);
    assert!(r.m.store().lease.is_none());
}

/// A9: the lease expires at exactly lease_timeout.
#[test]
fn lease_expiry() {
    let mut r = Rig::new();
    r.at(0, telemetry(false, true, MODE_GUIDED));
    r.acquire("a");
    let granted = r.now_ms;
    r.at(granted + 499, telemetry(false, true, MODE_GUIDED));
    assert_eq!(r.m.state_name(), "controlled");
    r.at(granted + 500, telemetry(false, true, MODE_GUIDED));
    assert_eq!(r.m.state_name(), "uncontrolled");
}

/// A17: DISARM in the air is refused and nothing is sent; stale state is unknown.
#[test]
fn disarm_in_flight_never_sent() {
    let mut r = Rig::new();
    r.flying();
    let a = r.acquire("a");
    let out = r.after(5, vec![Inbound::Command { req_id: 1, lease_id: a, kind: CommandKind::Disarm, mode: String::new(), altitude_m: 0.0 }]);
    assert_eq!(replies(&out), vec![(1, CommandResult::Guarded, "in_flight".into())]);
    assert!(sent_commands(&out).is_empty());
    // 1600 ms without EXTENDED_SYS_STATE: state unknown (heartbeats keep the link).
    for _ in 0..16 {
        r.after(100, vec![Inbound::Heartbeat { custom_mode: MODE_GUIDED, base_mode: MAV_MODE_FLAG_SAFETY_ARMED }, Inbound::Keepalive { lease_id: a }]);
    }
    let out = r.after(5, vec![Inbound::Command { req_id: 2, lease_id: a, kind: CommandKind::Disarm, mode: String::new(), altitude_m: 0.0 }]);
    assert_eq!(replies(&out), vec![(2, CommandResult::Guarded, "state_unknown".into())]);
}

/// A19: setpoints are dropped until the autopilot reports the controller engaged.
#[test]
fn setpoints_wait_for_engagement() {
    let mut r = Rig::new();
    let mut ev = telemetry(true, false, MODE_GUIDED);
    ev.push(Inbound::GlobalOrigin { lat_e7: 0, lon_e7: 0, alt_mm: 0 });
    r.after(5, ev);
    let a = r.acquire("streamer");
    let mut ev = telemetry(true, false, MODE_GUIDED);
    ev.push(Inbound::FlatSetpoint { lease_id: a, flat: flat() });
    assert_eq!(setpoints(&r.after(20, ev)), 0);
    assert_eq!(r.m.store().drops.get("not_engaged"), Some(&1));
    let mut ev = telemetry(true, false, MODE_GUIDED);
    ev.push(Inbound::ControllerStatus { last_seq: 0, age_ms: 0, flags: INDI_ENGAGED });
    ev.push(Inbound::FlatSetpoint { lease_id: a, flat: flat() });
    assert_eq!(setpoints(&r.after(20, ev)), 1);
}

/// A26: a reserved higher class preempts; equal or lower classes are held off.
#[test]
fn preemption_by_priority() {
    let mut r = Rig::new();
    r.at(0, telemetry(false, true, MODE_GUIDED));
    let exec = r.acquire("mission_executive");
    r.after(5, vec![Inbound::Command { req_id: 1, lease_id: exec, kind: CommandKind::Arm, mode: String::new(), altitude_m: 0.0 }]);
    let out = r.after(5, vec![Inbound::AcquireControl { req_id: 2, client_id: "contingency_manager".into() }]);
    assert_eq!(replies(&out), vec![(1, CommandResult::Preempted, "preempted".into())]);
    assert!(out.iter().any(|o| matches!(o, Outbound::AcquireReply { req_id: 2, granted: true, priority: 0, .. })));
    let out = r.after(5, vec![
        Inbound::AcquireControl { req_id: 3, client_id: "someone".into() },
        Inbound::Command { req_id: 4, lease_id: exec, kind: CommandKind::Arm, mode: String::new(), altitude_m: 0.0 },
    ]);
    assert!(out.iter().any(|o| matches!(o, Outbound::AcquireReply { req_id: 3, granted: false, .. })));
    assert_eq!(replies(&out), vec![(4, CommandResult::Preempted, "preempted".into())]);
    // A late COMMAND_ACK for the preempted command is not delivered to anyone.
    let mut ev = telemetry(false, true, MODE_GUIDED);
    ev.push(Inbound::CommandAck { command: CMD_COMPONENT_ARM_DISARM, result: 0 });
    assert!(replies(&r.after(5, ev)).is_empty());
}

/// A21: airborne with a route verified at t: heartbeats until t+9999 ms,
/// none from t+10 000 ms.
#[test]
fn heartbeat_withheld_when_route_goes_stale() {
    let mut r = Rig::new();
    r.flying();
    // Upload one route, answering the mission protocol like ArduPilot.
    let pts = vec![Vec3::new(10.0, 0.0, -10.0), Vec3::new(0.0, 0.0, -10.0)];
    let mut out = r.after(5, vec![Inbound::ContingencyRoute { client_id: "x".into(), frame_id: "local_ned".into(), points: pts }]);
    let verified_at;
    let mut mission: Vec<MissionItem> = Vec::new();
    loop {
        let mut ev = telemetry(true, false, MODE_GUIDED);
        for o in &out {
            match o {
                Outbound::MissionCount { count } => {
                    mission.resize(usize::from(*count), MissionItem::default());
                    ev.extend((0..*count).map(|seq| Inbound::MissionRequest { seq }));
                }
                Outbound::MissionItem(i) => mission[usize::from(i.seq)] = *i,
                Outbound::MissionRead { seq } => ev.push(Inbound::MissionItemRead(mission[usize::from(*seq)])),
                _ => {}
            }
        }
        if out.iter().any(|o| matches!(o, Outbound::MissionItem(_))) && !out.iter().any(|o| matches!(o, Outbound::MissionCount { .. })) {
            ev.push(Inbound::MissionAck { result: MAV_MISSION_ACCEPTED });
        }
        out = r.after(5, ev);
        if r.m.store().uploader.active.is_some() {
            verified_at = r.m.store().uploader.active.as_ref().unwrap().received_ns / MS;
            break;
        }
    }
    let mut last_hb = 0;
    while r.now_ms < verified_at + 12_000 {
        let out = r.keep_alive(100, true);
        if heartbeats(&out) > 0 {
            last_hb = r.now_ms;
        }
    }
    assert!(last_hb >= verified_at + 9_000 && last_hb < verified_at + 10_000, "last heartbeat at {last_hb}, route at {verified_at}");
    assert!(!r.m.store().heartbeat_allowed().0);
}

/// HB on the ground: no route needed.
#[test]
fn heartbeat_on_the_ground_without_route() {
    let mut r = Rig::new();
    let out = r.at(0, telemetry(false, true, MODE_GUIDED));
    assert_eq!(heartbeats(&out), 1);
}

fn log_controls(out: &[Outbound]) -> Vec<bool> {
    out.iter()
        .filter_map(|o| match o {
            Outbound::LogControl { start } => Some(*start),
            _ => None,
        })
        .collect()
}

fn link_log_rolls(out: &[Outbound]) -> usize {
    out.iter().filter(|o| matches!(o, Outbound::ArmingEdge { .. })).count()
}

/// LG: the DataFlash stream opens on connect, before arming (ArduPilot's
/// MAVLink log backend fails the arming check otherwise), and stays open
/// through arming.
#[test]
fn logging_opens_on_connect_and_survives_arming() {
    let mut r = Rig::new();
    assert_eq!(log_controls(&r.at(0, telemetry(false, true, MODE_GUIDED))), vec![true]);
    let out = r.after(5, telemetry(true, true, MODE_GUIDED));
    assert!(log_controls(&out).is_empty());
    assert_eq!(link_log_rolls(&out), 1, "arming edge");
}

/// LG, `while_armed`: the stream restarts (a new file) log_rotate_delay
/// after a disarm, once per arming session, and not before the delay.
#[test]
fn logging_rotates_after_each_disarm() {
    let mut r = Rig::new();
    r.at(0, telemetry(false, true, MODE_GUIDED));
    r.after(5, telemetry(true, true, MODE_GUIDED));
    let out = r.after(500, telemetry(false, true, MODE_GUIDED));
    assert!(log_controls(&out).is_empty(), "not before the delay");
    assert_eq!(link_log_rolls(&out), 1, "disarm edge");
    for _ in 0..19 {
        assert!(log_controls(&r.after(1000, telemetry(false, true, MODE_GUIDED))).is_empty(), "autopilot still logging the tail");
    }
    assert_eq!(log_controls(&r.after(1000, telemetry(false, true, MODE_GUIDED))), vec![false, true]);
    assert!(log_controls(&r.after(5000, telemetry(false, true, MODE_GUIDED))).is_empty(), "once per session");
}

/// LG, re-arming within the delay keeps the session (and its file).
#[test]
fn logging_keeps_the_file_when_rearmed_within_the_delay() {
    let mut r = Rig::new();
    r.at(0, telemetry(false, true, MODE_GUIDED));
    r.after(5, telemetry(true, true, MODE_GUIDED));
    r.after(500, telemetry(false, true, MODE_GUIDED));
    r.after(5000, telemetry(true, true, MODE_GUIDED));
    assert!(log_controls(&r.after(30_000, telemetry(true, true, MODE_GUIDED))).is_empty());
}

/// LG, `always`: one stream per connection, no rotation.
#[test]
fn logging_always_never_rotates() {
    let mut r = Rig::with(GatewayConfig { log_mode: LogMode::Always, ..GatewayConfig::default() });
    r.at(0, telemetry(false, true, MODE_GUIDED));
    r.after(5, telemetry(true, true, MODE_GUIDED));
    r.after(500, telemetry(false, true, MODE_GUIDED));
    assert!(log_controls(&r.after(30_000, telemetry(false, true, MODE_GUIDED))).is_empty());
}

/// AUTO_RTL (the landing sequence after the failsafe's `DO_LAND_START`
/// jump) counts as flying the route, like AUTO.
#[test]
fn landing_sequence_is_reported_as_contingency() {
    let mut r = Rig::new();
    for (mode, expected) in [(MODE_GUIDED, false), (MODE_AUTO, true), (MODE_AUTO_RTL, true)] {
        let out = r.after(600, telemetry(true, false, mode));
        let status = out
            .iter()
            .rev()
            .find_map(|o| match o {
                Outbound::ContingencyStatus(s) => Some(s.autopilot_in_contingency),
                _ => None,
            })
            .expect("contingency status at 2 Hz");
        assert_eq!(status, expected, "mode {mode}");
    }
}
