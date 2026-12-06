//! Contingency route (SPEC.md, Contingency route): validation (RV), the fixed
//! two-slot mission layout, encoding, and the upload region U that keeps a
//! verified route behind the jump pointer.
//!
//! Layout, with N = `slot_items`:
//!   seq 0            home (ArduPilot replaces it)
//!   seq 1            DO_LAND_START
//!   seq 2            DO_JUMP → first item of the active slot (the pointer)
//!   seq 3 .. 3+N-1   slot A: DO_CHANGE_SPEED, NAV_WAYPOINTs, NAV_LAND, padding
//!   seq 3+N ..       slot B: same shape
//!
//! A route is written to the inactive slot and read back before the pointer
//! moves, so a failed upload never touches the route the autopilot would fly.

use crate::config::{GatewayConfig, RouteSource};
use crate::geo::Origin;
use crate::mav::*;
use crate::types::{MissionItem, Outbound, Vec3};

pub const POINTER_SEQ: u16 = 2;
const LAND_START_SEQ: u16 = 1;
const FIRST_SLOT_SEQ: u16 = 3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Slot {
    A,
    B,
}

impl Slot {
    pub fn other(self) -> Self {
        match self {
            Slot::A => Slot::B,
            Slot::B => Slot::A,
        }
    }
    pub fn name(self) -> &'static str {
        match self {
            Slot::A => "A",
            Slot::B => "B",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    pub slot_items: u16,
}

impl Layout {
    pub fn slot_start(&self, slot: Slot) -> u16 {
        match slot {
            Slot::A => FIRST_SLOT_SEQ,
            Slot::B => FIRST_SLOT_SEQ + self.slot_items,
        }
    }
    pub fn slot_end(&self, slot: Slot) -> u16 {
        self.slot_start(slot) + self.slot_items - 1
    }
    pub fn total(&self) -> u16 {
        FIRST_SLOT_SEQ + 2 * self.slot_items
    }
}

/// A validated route, with the cycle time it was received.
#[derive(Debug, Clone, PartialEq)]
pub struct Route {
    pub points: Vec<Vec3>,
    pub received_ns: u64,
}

/// Rule RV: first failing check, in spec order.
pub fn validate(
    cfg: &GatewayConfig,
    client_id: &str,
    frame_id: &str,
    points: &[Vec3],
    origin: Option<Origin>,
) -> Result<(), &'static str> {
    if cfg.route_source == RouteSource::ContingencyManagerOnly
        && cfg.contingency_client_id() != Some(client_id)
    {
        return Err("unauthorized_source");
    }
    if frame_id != "local_ned" {
        return Err("bad_frame");
    }
    if points.len() < 2 || points.len() > cfg.route_points_max() {
        return Err("bad_point_count");
    }
    if points.iter().any(|p| !p.is_finite()) {
        return Err("non_finite");
    }
    if points.iter().any(|p| p.x.hypot(p.y) > cfg.route_radius_max_m) {
        return Err("too_far");
    }
    let flying = &points[..points.len() - 1];
    if flying.iter().any(|p| -p.z < cfg.route_alt_min_m) {
        return Err("too_low");
    }
    if origin.is_none() {
        return Err("origin_unknown");
    }
    Ok(())
}

fn item(seq: u16, frame: u8, command: u16, p: [f32; 4], x: i32, y: i32, z: f32) -> MissionItem {
    MissionItem { seq, frame, command, p1: p[0], p2: p[1], p3: p[2], p4: p[3], x, y, z }
}

/// The items of one slot for a route: speed, waypoints, landing, padding.
pub fn encode_slot(
    cfg: &GatewayConfig,
    layout: Layout,
    slot: Slot,
    points: &[Vec3],
    origin: Origin,
) -> Vec<MissionItem> {
    let start = layout.slot_start(slot);
    let mut items = Vec::with_capacity(usize::from(layout.slot_items));
    items.push(item(start, FRAME_MISSION, CMD_DO_CHANGE_SPEED, [1.0, cfg.contingency_speed_mps, -1.0, 0.0], 0, 0, 0.0));
    let (last, flying) = points.split_last().expect("validated route has points");
    for p in flying {
        let (lat, lon, alt) = origin.to_global(p.x, p.y, p.z);
        let seq = start + items.len() as u16;
        // Copter stores none of a waypoint's parameters but the delay (p1), so
        // anything else would read back as zero and fail verification.
        items.push(item(seq, FRAME_GLOBAL, CMD_NAV_WAYPOINT, [0.0; 4], lat, lon, alt as f32));
    }
    let (lat, lon, _) = origin.to_global(last.x, last.y, 0.0);
    // ArduPilot reads NAV_LAND's p4 back as a yaw direction, ±1.
    let land = |seq| item(seq, FRAME_GLOBAL, CMD_NAV_LAND, [0.0, 0.0, 0.0, 1.0], lat, lon, origin.alt_amsl_m as f32);
    while items.len() < usize::from(layout.slot_items) {
        let seq = start + items.len() as u16;
        items.push(land(seq));
    }
    items
}

pub fn pointer_item(layout: Layout, slot: Slot) -> MissionItem {
    item(POINTER_SEQ, FRAME_MISSION, CMD_DO_JUMP, [f32::from(layout.slot_start(slot)), -1.0, 0.0, 0.0], 0, 0, 0.0)
}

fn land_start_item(origin: Origin) -> MissionItem {
    let (lat, lon, _) = origin.to_global(0.0, 0.0, 0.0);
    item(LAND_START_SEQ, FRAME_GLOBAL, CMD_DO_LAND_START, [0.0; 4], lat, lon, 0.0)
}

fn home_item(origin: Origin) -> MissionItem {
    let (lat, lon, alt) = origin.to_global(0.0, 0.0, 0.0);
    item(0, FRAME_GLOBAL, CMD_NAV_WAYPOINT, [0.0; 4], lat, lon, alt as f32)
}

/// Read-back comparison. ArduPilot stores some fields in reduced precision
/// (altitudes in centimetres, small parameters in narrow integers), so
/// floats are compared with a tolerance; ids and coordinates exactly.
pub fn matches(expected: &MissionItem, got: &MissionItem) -> bool {
    let close = |a: f32, b: f32| (a - b).abs() <= 0.02 + 1e-3 * a.abs();
    expected.seq == got.seq
        && expected.command == got.command
        && expected.x == got.x
        && expected.y == got.y
        && close(expected.z, got.z)
        && close(expected.p1, got.p1)
        && close(expected.p2, got.p2)
        && close(expected.p3, got.p3)
        && close(expected.p4, got.p4)
}

/// Upload region U (SPEC.md table U0–U5).
#[derive(Debug, Clone, PartialEq)]
pub enum UploadState {
    /// U0: the layout on the autopilot is unconfirmed; the next upload is a
    /// full mission.
    NoLayout,
    /// U1: idle.
    Ready,
    /// U0 in progress: full upload, then full read-back.
    WritingFull,
    VerifyingFull { next: u16 },
    /// U2–U5.
    WritingSlot(Slot),
    VerifyingSlot { slot: Slot, next: u16 },
    WritingPointer(Slot),
    VerifyingPointer(Slot),
}

impl UploadState {
    pub fn name(&self) -> &'static str {
        match self {
            UploadState::NoLayout => "no_layout",
            UploadState::Ready => "ready",
            UploadState::WritingFull => "writing_full",
            UploadState::VerifyingFull { .. } => "verifying_full",
            UploadState::WritingSlot(_) => "writing_slot",
            UploadState::VerifyingSlot { .. } => "verifying_slot",
            UploadState::WritingPointer(_) => "writing_pointer",
            UploadState::VerifyingPointer(_) => "verifying_pointer",
        }
    }
    fn busy(&self) -> bool {
        !matches!(self, UploadState::NoLayout | UploadState::Ready)
    }
}

/// The route the pointer selects, verified on the autopilot.
#[derive(Debug, Clone, PartialEq)]
pub struct Active {
    pub slot: Slot,
    pub received_ns: u64,
    pub points: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Uploader {
    pub state: UploadState,
    pub active: Option<Active>,
    pub queued: Option<Route>,
    /// Route being uploaded and its encoded items (by seq).
    job_route: Option<Route>,
    job_items: Vec<MissionItem>,
    step_deadline_ns: u64,
    job_deadline_ns: u64,
    pub last_error: String,
    pub paused_auto: bool,
}

impl Default for Uploader {
    fn default() -> Self {
        Self {
            state: UploadState::NoLayout,
            active: None,
            queued: None,
            job_route: None,
            job_items: Vec::new(),
            step_deadline_ns: 0,
            job_deadline_ns: 0,
            last_error: String::new(),
            paused_auto: false,
        }
    }
}

const MS: u64 = 1_000_000;

impl Uploader {
    /// A validated route arrives; it replaces any queued one.
    pub fn offer(&mut self, route: Route) {
        self.queued = Some(route);
    }

    /// The layout can no longer be assumed (link loss). The autopilot keeps
    /// its mission, so the active route stays; the next upload is full.
    pub fn layout_unconfirmed(&mut self, reason: &str) {
        self.abort(reason);
        self.state = UploadState::NoLayout;
    }

    /// The mission was overwritten by someone else (a GCS upload): nothing
    /// verified is on board any more.
    pub fn mission_overwritten(&mut self) {
        self.layout_unconfirmed("gcs_mission_overwrite");
        self.active = None;
    }

    fn abort(&mut self, reason: &str) {
        if self.state.busy() {
            self.last_error = reason.to_string();
        }
        self.job_route = None;
        self.job_items.clear();
    }

    fn fail(&mut self, reason: &str) {
        let pointer_stage = matches!(self.state, UploadState::WritingPointer(_) | UploadState::VerifyingPointer(_));
        self.abort(reason);
        self.last_error = reason.to_string();
        // Before the pointer moves nothing in use changed. After a pointer
        // failure its value is unknown, but both slots hold verified routes,
        // so the active route stays and the next upload re-lays the mission.
        self.state = if pointer_stage { UploadState::NoLayout } else { UploadState::Ready };
    }

    fn expected(&self, seq: u16) -> Option<MissionItem> {
        self.job_items.iter().find(|i| i.seq == seq).copied()
    }

    /// Start a job if idle and allowed; check deadlines. Called at cycle end.
    pub fn tick(
        &mut self,
        cfg: &GatewayConfig,
        now_ns: u64,
        link_up: bool,
        in_auto: bool,
        origin: Option<Origin>,
        out: &mut Vec<Outbound>,
    ) {
        self.paused_auto = in_auto;
        if self.state.busy() {
            if !link_up {
                self.layout_unconfirmed("link_lost");
            } else if now_ns >= self.step_deadline_ns || now_ns >= self.job_deadline_ns {
                self.fail("timeout");
            }
            return;
        }
        if !link_up || in_auto {
            return;
        }
        let (Some(origin), Some(route)) = (origin, self.queued.take()) else {
            return;
        };
        let layout = Layout { slot_items: cfg.slot_items };
        self.job_deadline_ns = now_ns + cfg.upload_deadline_ms * MS;
        self.step_deadline_ns = now_ns + cfg.mission_step_timeout_ms * MS;
        match (&self.state, &self.active) {
            (UploadState::Ready, Some(active)) => {
                let slot = active.slot.other();
                self.job_items = encode_slot(cfg, layout, slot, &route.points, origin);
                out.push(Outbound::MissionWritePartial { start: layout.slot_start(slot), end: layout.slot_end(slot) });
                self.state = UploadState::WritingSlot(slot);
            }
            _ => {
                let mut items = vec![home_item(origin), land_start_item(origin), pointer_item(layout, Slot::A)];
                items.extend(encode_slot(cfg, layout, Slot::A, &route.points, origin));
                items.extend(encode_slot(cfg, layout, Slot::B, &route.points, origin));
                self.job_items = items;
                out.push(Outbound::MissionCount { count: layout.total() });
                self.state = UploadState::WritingFull;
            }
        }
        self.job_route = Some(route);
    }

    /// The autopilot asks for an item while we are writing.
    pub fn on_request(&mut self, cfg: &GatewayConfig, now_ns: u64, seq: u16, out: &mut Vec<Outbound>) {
        if !matches!(self.state, UploadState::WritingFull | UploadState::WritingSlot(_) | UploadState::WritingPointer(_)) {
            return;
        }
        if let Some(item) = self.expected(seq) {
            out.push(Outbound::MissionItem(item));
            self.step_deadline_ns = now_ns + cfg.mission_step_timeout_ms * MS;
        } else {
            self.fail("unexpected_request");
        }
    }

    pub fn on_ack(&mut self, cfg: &GatewayConfig, now_ns: u64, result: u8, out: &mut Vec<Outbound>) {
        let accepted = result == MAV_MISSION_ACCEPTED;
        let layout = Layout { slot_items: cfg.slot_items };
        let next_state = match self.state {
            UploadState::WritingFull if accepted => {
                out.push(Outbound::MissionRead { seq: LAND_START_SEQ });
                UploadState::VerifyingFull { next: LAND_START_SEQ }
            }
            UploadState::WritingSlot(slot) if accepted => {
                let first = layout.slot_start(slot);
                out.push(Outbound::MissionRead { seq: first });
                UploadState::VerifyingSlot { slot, next: first }
            }
            UploadState::WritingPointer(slot) if accepted => {
                out.push(Outbound::MissionRead { seq: POINTER_SEQ });
                UploadState::VerifyingPointer(slot)
            }
            UploadState::WritingFull | UploadState::WritingSlot(_) | UploadState::WritingPointer(_) => {
                self.fail("mission_ack_error");
                return;
            }
            _ => return,
        };
        self.state = next_state;
        self.step_deadline_ns = now_ns + cfg.mission_step_timeout_ms * MS;
    }

    pub fn on_item_read(&mut self, cfg: &GatewayConfig, now_ns: u64, got: MissionItem, out: &mut Vec<Outbound>) {
        let layout = Layout { slot_items: cfg.slot_items };
        let (seq, last) = match self.state {
            UploadState::VerifyingFull { next } => (next, layout.total() - 1),
            UploadState::VerifyingSlot { slot, next } => (next, layout.slot_end(slot)),
            UploadState::VerifyingPointer(_) => (POINTER_SEQ, POINTER_SEQ),
            _ => return,
        };
        if got.seq != seq {
            return; // a stale or duplicate reply; the step deadline still applies
        }
        let expected = match &self.state {
            UploadState::VerifyingPointer(slot) => Some(pointer_item(layout, *slot)),
            _ => self.expected(seq),
        };
        if !expected.is_some_and(|e| matches(&e, &got)) {
            self.fail("readback_mismatch");
            return;
        }
        self.step_deadline_ns = now_ns + cfg.mission_step_timeout_ms * MS;
        if seq < last {
            out.push(Outbound::MissionRead { seq: seq + 1 });
            self.state = match self.state {
                UploadState::VerifyingFull { .. } => UploadState::VerifyingFull { next: seq + 1 },
                UploadState::VerifyingSlot { slot, .. } => UploadState::VerifyingSlot { slot, next: seq + 1 },
                ref s => s.clone(),
            };
            return;
        }
        match self.state {
            UploadState::VerifyingFull { .. } => self.activate(Slot::A),
            UploadState::VerifyingSlot { slot, .. } => {
                self.job_items = vec![pointer_item(layout, slot)];
                out.push(Outbound::MissionWritePartial { start: POINTER_SEQ, end: POINTER_SEQ });
                self.state = UploadState::WritingPointer(slot);
            }
            UploadState::VerifyingPointer(slot) => self.activate(slot),
            _ => {}
        }
    }

    fn activate(&mut self, slot: Slot) {
        if let Some(route) = self.job_route.take() {
            self.active = Some(Active { slot, received_ns: route.received_ns, points: route.points.len() });
        }
        self.job_items.clear();
        self.last_error.clear();
        self.state = UploadState::Ready;
    }

    /// Age of the active route at `now_ns`, if one is verified.
    pub fn active_age_ns(&self, now_ns: u64) -> Option<u64> {
        self.active.as_ref().map(|a| now_ns.saturating_sub(a.received_ns))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn origin() -> Origin {
        Origin::from_e7(-353_632_621, 1_491_652_374, 584_000)
    }

    fn cfg() -> GatewayConfig {
        GatewayConfig { route_source: RouteSource::Any, ..GatewayConfig::default() }
    }

    fn route(t: u64) -> Route {
        Route { points: vec![Vec3::new(10.0, 0.0, -10.0), Vec3::new(0.0, 0.0, -10.0)], received_ns: t }
    }

    #[test]
    fn rv_reports_first_failure() {
        let c = GatewayConfig::default(); // contingency_manager_only
        let ok = [Vec3::new(1.0, 0.0, -10.0), Vec3::new(0.0, 0.0, 0.0)];
        assert_eq!(validate(&c, "trajectory_streamer", "local_ned", &ok, Some(origin())), Err("unauthorized_source"));
        assert_eq!(validate(&c, "contingency_manager", "map", &ok, Some(origin())), Err("bad_frame"));
        let c = cfg();
        assert_eq!(validate(&c, "x", "local_ned", &ok[..1], Some(origin())), Err("bad_point_count"));
        let many = vec![Vec3::new(0.0, 0.0, -10.0); 31];
        assert_eq!(validate(&c, "x", "local_ned", &many, Some(origin())), Err("bad_point_count"));
        let nan = [Vec3::new(f64::NAN, 0.0, -10.0), Vec3::new(0.0, 0.0, 0.0)];
        assert_eq!(validate(&c, "x", "local_ned", &nan, Some(origin())), Err("non_finite"));
        let far = [Vec3::new(2500.0, 0.0, -10.0), Vec3::new(0.0, 0.0, 0.0)];
        assert_eq!(validate(&c, "x", "local_ned", &far, Some(origin())), Err("too_far"));
        let low = [Vec3::new(1.0, 0.0, -4.0), Vec3::new(0.0, 0.0, 0.0)];
        assert_eq!(validate(&c, "x", "local_ned", &low, Some(origin())), Err("too_low"));
        assert_eq!(validate(&c, "x", "local_ned", &ok, None), Err("origin_unknown"));
        assert_eq!(validate(&c, "x", "local_ned", &ok, Some(origin())), Ok(()));
    }

    #[test]
    fn slot_shape() {
        let c = cfg();
        let layout = Layout { slot_items: c.slot_items };
        let items = encode_slot(&c, layout, Slot::B, &route(0).points, origin());
        assert_eq!(items.len(), 32);
        assert_eq!(items[0].seq, 35);
        assert_eq!(items[0].command, CMD_DO_CHANGE_SPEED);
        assert_eq!(items[1].command, CMD_NAV_WAYPOINT);
        assert!((items[1].z - 594.0).abs() < 1e-3);
        assert!(items[2..].iter().all(|i| i.command == CMD_NAV_LAND));
        assert_eq!(layout.total(), 67);
        assert_eq!(pointer_item(layout, Slot::B).p1, 35.0);
    }

    /// Drive the full-upload protocol the way ArduPilot answers it.
    fn complete(u: &mut Uploader, c: &GatewayConfig, now: &mut u64, autopilot: &mut Vec<MissionItem>) {
        let mut out = Vec::new();
        u.tick(c, *now, true, false, Some(origin()), &mut out);
        while let Some(msg) = out.pop() {
            *now += 1_000_000;
            let mut next = Vec::new();
            match msg {
                Outbound::MissionCount { count } => {
                    autopilot.resize(usize::from(count), MissionItem::default());
                    for seq in 0..count {
                        u.on_request(c, *now, seq, &mut next);
                    }
                    for m in next.drain(..) {
                        if let Outbound::MissionItem(i) = m {
                            autopilot[usize::from(i.seq)] = i;
                        }
                    }
                    u.on_ack(c, *now, MAV_MISSION_ACCEPTED, &mut next);
                }
                Outbound::MissionWritePartial { start, end } => {
                    for seq in start..=end {
                        u.on_request(c, *now, seq, &mut next);
                    }
                    for m in next.drain(..) {
                        if let Outbound::MissionItem(i) = m {
                            autopilot[usize::from(i.seq)] = i;
                        }
                    }
                    u.on_ack(c, *now, MAV_MISSION_ACCEPTED, &mut next);
                }
                Outbound::MissionRead { seq } => {
                    let item = autopilot[usize::from(seq)];
                    u.on_item_read(c, *now, item, &mut next);
                }
                _ => {}
            }
            out.extend(next);
        }
    }

    #[test]
    fn full_then_alternating_slots() {
        let c = cfg();
        let mut u = Uploader::default();
        let mut now = 1_000_000_000;
        let mut autopilot = Vec::new();
        u.offer(route(now));
        complete(&mut u, &c, &mut now, &mut autopilot);
        assert_eq!(u.state, UploadState::Ready);
        assert_eq!(u.active.as_ref().unwrap().slot, Slot::A);

        u.offer(route(now));
        complete(&mut u, &c, &mut now, &mut autopilot);
        assert_eq!(u.active.as_ref().unwrap().slot, Slot::B);
        assert_eq!(autopilot[2].p1, 35.0); // pointer now at slot B

        u.offer(route(now));
        complete(&mut u, &c, &mut now, &mut autopilot);
        assert_eq!(u.active.as_ref().unwrap().slot, Slot::A);
        assert_eq!(autopilot[2].p1, 3.0);
    }

    /// A23: a slot-write error or a read-back mismatch leaves the active slot
    /// and the pointer unchanged.
    #[test]
    fn failed_slot_upload_keeps_the_active_route() {
        let c = cfg();
        let mut u = Uploader::default();
        let mut now = 1_000_000_000;
        let mut autopilot = Vec::new();
        u.offer(route(now));
        complete(&mut u, &c, &mut now, &mut autopilot);
        let before = autopilot.clone();
        let mut out = Vec::new();
        u.offer(route(now + 5_000_000_000));
        u.tick(&c, now, true, false, Some(origin()), &mut out);
        assert!(matches!(u.state, UploadState::WritingSlot(Slot::B)));
        u.on_ack(&c, now, 1, &mut out); // MAV_MISSION_ERROR
        assert_eq!(u.state, UploadState::Ready);
        assert_eq!(u.active.as_ref().unwrap().slot, Slot::A);
        assert_eq!(autopilot, before);
        assert_eq!(u.last_error, "mission_ack_error");
    }

    /// A24: a pointer write that times out leaves the layout unconfirmed but
    /// the previous route active.
    #[test]
    fn pointer_timeout_goes_to_no_layout() {
        let c = cfg();
        let mut u = Uploader::default();
        let mut now = 1_000_000_000;
        let mut autopilot = Vec::new();
        u.offer(route(now));
        complete(&mut u, &c, &mut now, &mut autopilot);
        u.state = UploadState::WritingPointer(Slot::B);
        u.step_deadline_ns = now;
        let mut out = Vec::new();
        u.tick(&c, now, true, false, Some(origin()), &mut out);
        assert_eq!(u.state, UploadState::NoLayout);
        assert_eq!(u.active.as_ref().unwrap().slot, Slot::A);
    }

    /// A25: no mission writes while the autopilot flies a route in AUTO.
    #[test]
    fn paused_in_auto() {
        let c = cfg();
        let mut u = Uploader::default();
        let mut out = Vec::new();
        u.offer(route(0));
        u.tick(&c, 0, true, true, Some(origin()), &mut out);
        assert!(out.is_empty());
        assert!(u.queued.is_some());
        assert!(u.paused_auto);
    }
}
