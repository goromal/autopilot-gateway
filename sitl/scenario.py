"""Flies ArduPilot SITL through the gateway's ROS 2 interface and checks the
DataFlash log the gateway streamed.

Phases (each prints PASS/FAIL lines; the exit status is the overall result):
  flight       lease, route upload, GUIDED, arm, takeoff, engage, 15 s of
               flat setpoints on a circle, disarm-in-flight refused, land.
  sessions     two short flights in one run: the DataFlash stream must
               restart after the first disarm, giving one complete file per
               arming session.
  contingency  as flight up to the setpoints, then the client stops
               publishing routes: the gateway must withhold its heartbeat
               after route_stale and the autopilot must fly the route (AUTO)
               and land.
"""

import argparse
import glob
import math
import os
import sys
import threading
import time

import rclpy
from autopilot_gateway_interfaces.msg import (
    ContingencyRoute,
    ContingencyStatus,
    FlatSetpoint,
    GatewayStatus,
    Keepalive,
    StatusText,
    VehicleState,
)
from autopilot_gateway_interfaces.srv import AcquireControl, Command, ReleaseControl
from geometry_msgs.msg import PoseStamped, Vector3
from tf2_msgs.msg import TFMessage
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

NS = "/autopilot"
MODE_AUTO = 3
MODE_AUTO_RTL = 27  # AUTO after a DO_LAND_START jump
LANDED_ON_GROUND = 1
RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append((name, ok))
    print(f"{'PASS' if ok else 'FAIL'}: {name} {detail}", flush=True)
    return ok


class Client(Node):
    def __init__(self):
        super().__init__("gateway_scenario")
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.setpoint_pub = self.create_publisher(FlatSetpoint, f"{NS}/flat_setpoint", best_effort)
        self.keepalive_pub = self.create_publisher(Keepalive, f"{NS}/keepalive", best_effort)
        self.route_pub = self.create_publisher(ContingencyRoute, f"{NS}/contingency_route", reliable)
        self.state = None
        self.gw = None
        self.cont = None
        self.create_subscription(VehicleState, f"{NS}/vehicle_state", self._state, reliable)
        self.create_subscription(GatewayStatus, f"{NS}/gateway_status", lambda m: setattr(self, "gw", m), reliable)
        self.create_subscription(ContingencyStatus, f"{NS}/contingency_status", lambda m: setattr(self, "cont", m), reliable)
        self.create_subscription(StatusText, f"{NS}/status_text", self._text, QoSProfile(depth=50))
        self.pose = None
        self.tf = None
        self.create_subscription(PoseStamped, f"{NS}/pose", lambda m: setattr(self, "pose", m), reliable)
        self.create_subscription(TFMessage, "/tf", lambda m: setattr(self, "tf", m), QoSProfile(depth=100))
        self.acquire_cli = self.create_client(AcquireControl, f"{NS}/acquire_control")
        self.release_cli = self.create_client(ReleaseControl, f"{NS}/release_control")
        self.command_cli = self.create_client(Command, f"{NS}/command")
        self.lease = 0
        self.publish_routes = True
        self.max_alt = 0.0
        self.track_err = []

    def _state(self, m):
        self.state = m
        self.max_alt = max(self.max_alt, -m.position_ned.z)

    def _text(self, m):
        print(f"  [autopilot] {m.text}", flush=True)

    def call(self, client, request, timeout=10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        future = client.call_async(request)
        deadline = time.time() + timeout
        while not future.done() and time.time() < deadline:
            time.sleep(0.01)
        return future.result() if future.done() else None

    def command(self, kind, mode="", altitude_m=0.0):
        req = Command.Request(lease_id=self.lease, kind=kind, mode=mode, altitude_m=float(altitude_m))
        return self.call(self.command_cli, req)

    def route(self, points):
        msg = ContingencyRoute(client_id="mission_executive")
        msg.path.header.frame_id = "local_ned"
        for x, y, z in points:
            pose = PoseStamped()
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = float(x), float(y), float(z)
            msg.path.poses.append(pose)
        self.route_pub.publish(msg)


def wait_for(pred, timeout, period=0.05):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if pred():
            return True
        time.sleep(period)
    return False


def route_loop(node, stop):
    # Straight line from wherever the vehicle is back above home, then land at home.
    while not stop.is_set():
        if node.publish_routes and node.state is not None:
            p = node.state.position_ned
            alt = min(p.z, -10.0)
            node.route([(p.x, p.y, alt), (0.0, 0.0, alt), (0.0, 0.0, 0.0)])
        stop.wait(5.0)


def keepalive_loop(node, stop):
    # Renews the lease (lease_timeout 500 ms) whether or not setpoints flow.
    while not stop.is_set():
        if node.lease:
            node.keepalive_pub.publish(Keepalive(lease_id=node.lease))
        stop.wait(0.1)


def take_off(node):
    if not check("link up", wait_for(lambda: node.state is not None and node.state.link_up, 60)):
        return False
    r = node.call(node.acquire_cli, AcquireControl.Request(client_id="mission_executive"))
    if not check("lease granted", r is not None and r.granted, r and r.reason):
        return False
    node.lease = r.lease_id
    if not check("route active", wait_for(lambda: node.cont is not None and node.cont.active_slot not in ("", "none"), 90),
                 node.cont and f"upload_state={node.cont.upload_state} error={node.cont.last_error}"):
        return False
    r = node.command(Command.Request.SET_MODE, mode="GUIDED")
    check("GUIDED accepted", r is not None and r.result == Command.Response.ACCEPTED, r and r.reason)
    wait_for(lambda: node.state.custom_mode == 4, 5)
    armed = False
    deadline = time.time() + 120
    while time.time() < deadline and not armed:
        r = node.command(Command.Request.ARM)
        armed = r is not None and r.result == Command.Response.ACCEPTED
        if not armed:
            time.sleep(2)
    if not check("armed", armed, r and f"result={r.result} mav={r.mav_result} {r.reason}"):
        return False
    # ACCEPTED means the autopilot took the command; the state confirms it.
    if not check("armed in vehicle state", wait_for(lambda: node.state.armed, 5)):
        return False
    r = node.command(Command.Request.TAKEOFF, altitude_m=10.0)
    if not check("takeoff accepted", r is not None and r.result == Command.Response.ACCEPTED, r and f"{r.result} {r.reason}"):
        return False
    if not check("climbed to 9 m", wait_for(lambda: -node.state.position_ned.z > 9.0, 60)):
        return False
    r = node.command(Command.Request.ENGAGE_CUSTOM)
    check("engage accepted", r is not None and r.result == Command.Response.ACCEPTED, r and f"{r.result} {r.reason}")
    return check("custom controller active", wait_for(lambda: node.state.custom_controller_active, 5))


def fly_circle(node, seconds=15.0, radius=3.0, period=10.0, alt=10.0):
    w = 2 * math.pi / period
    p0 = node.state.position_ned
    cx, cy = p0.x - radius, p0.y
    t0 = time.time()
    while time.time() - t0 < seconds:
        t = time.time() - t0
        c, s = math.cos(w * t), math.sin(w * t)
        sp = FlatSetpoint(lease_id=node.lease)
        sp.p = Vector3(x=cx + radius * c, y=cy + radius * s, z=-alt)
        sp.v = Vector3(x=-radius * w * s, y=radius * w * c, z=0.0)
        sp.a = Vector3(x=-radius * w * w * c, y=-radius * w * w * s, z=0.0)
        sp.j = Vector3(x=radius * w**3 * s, y=-radius * w**3 * c, z=0.0)
        sp.s = Vector3(x=radius * w**4 * c, y=radius * w**4 * s, z=0.0)
        node.setpoint_pub.publish(sp)
        if t > 5.0:
            q = node.state.position_ned
            node.track_err.append(math.hypot(q.x - sp.p.x, q.y - sp.p.y))
        time.sleep(0.02)
    rms = math.sqrt(sum(e * e for e in node.track_err) / max(1, len(node.track_err)))
    check("tracked the circle", rms < 1.5, f"rms={rms:.3f} m over {len(node.track_err)} samples")


def land(node):
    r = node.command(Command.Request.SET_MODE, mode="LAND")
    check("LAND accepted", r is not None and r.result == Command.Response.ACCEPTED, r and r.reason)
    return check("landed and disarmed", wait_for(lambda: not node.state.armed, 90))


def flight(node):
    if not take_off(node):
        return
    fly_circle(node)
    r = node.command(Command.Request.DISARM)
    check("disarm in flight refused", r is not None and r.result == Command.Response.GUARDED, r and f"{r.result} {r.reason}")
    land(node)
    r = node.call(node.release_cli, ReleaseControl.Request(lease_id=node.lease))
    check("lease released", r is not None and r.released, r and r.reason)
    node.lease = 0


def sessions(node):
    for n in (1, 2):
        if not take_off(node):
            return
        fly_circle(node, seconds=6.0)
        land(node)
        r = node.call(node.release_cli, ReleaseControl.Request(lease_id=node.lease))
        node.lease = 0
        # The stream restarts log_rotate_delay (20 s, past the autopilot's
        # 15 s post-disarm logging) after the disarm.
        time.sleep(25.0)


def contingency(node):
    if not take_off(node):
        return
    fly_circle(node, seconds=8.0)
    node.publish_routes = False
    stopped = time.time()
    withheld = wait_for(lambda: node.cont is not None and not node.cont.heartbeat_sending, 20)
    check("heartbeat withheld after route_stale", withheld,
          f"after {time.time() - stopped:.1f} s ({node.cont and node.cont.heartbeat_reason})")
    in_auto = wait_for(lambda: node.state.custom_mode in (MODE_AUTO, MODE_AUTO_RTL), 15)
    check("autopilot failsafe to the landing sequence", in_auto, f"mode={node.state.custom_mode}")
    check("status reports the contingency", wait_for(lambda: node.cont.autopilot_in_contingency, 3))
    check("landed on the route", wait_for(lambda: not node.state.armed, 180),
          f"final position {node.state.position_ned.x:.1f}, {node.state.position_ned.y:.1f}")


def standard_outputs(node):
    # Pose and TF in ROS conventions: ENU world (z up), FLU body.
    p = node.pose
    check("pose published in map (ENU)", p is not None and p.header.frame_id == "map", p and p.header.frame_id)
    if p is not None and node.state is not None:
        ned = node.state.position_ned
        enu = p.pose.position
        check("pose is the NED position in ENU",
              abs(enu.x - ned.y) < 0.5 and abs(enu.y - ned.x) < 0.5 and abs(enu.z + ned.z) < 0.5,
              f"enu=({enu.x:.2f},{enu.y:.2f},{enu.z:.2f}) ned=({ned.x:.2f},{ned.y:.2f},{ned.z:.2f})")
    t = node.tf
    check("map -> base_link on /tf", t is not None and any(
        tr.header.frame_id == "map" and tr.child_frame_id == "base_link" for tr in t.transforms))


def session_records(session_dir, expect):
    import json
    records = [json.load(open(f)) for f in sorted(glob.glob(os.path.join(session_dir, "*.json")))]
    print(f"  sessions: {records}")
    closed = [r for r in records if r["closed_by"] == "disarm"]
    check("one closed session record per flight", len(closed) == expect, f"{len(closed)} of {len(records)}")


def dataflash_coverage(log_dir, expect_files):
    from pymavlink import DFReader

    files = sorted(glob.glob(os.path.join(log_dir, "*.bin")), key=os.path.getmtime)
    if not check("dataflash file written", bool(files), log_dir):
        return
    totals = {}
    flights = 0
    for path in files:
        counts = {}
        log = DFReader.DFReader_binary(path)
        while True:
            m = log.recv_match(type=["FSP", "ICS", "MISW", "MAVC", "ATT"])
            if m is None:
                break
            counts[m.get_type()] = counts.get(m.get_type(), 0) + 1
        print(f"  {os.path.basename(path)}: {os.path.getsize(path)} bytes, {counts}")
        flights += counts.get("ATT", 0) > 0
        for k, v in counts.items():
            totals[k] = totals.get(k, 0) + v
    # Every arming session is a complete, self-describing file of its own; a
    # trailing file holds only the header of the next session.
    check("one complete file per arming session", flights == expect_files, f"{flights} of {len(files)} files have attitude data")
    for path in files[:expect_files]:
        log = DFReader.DFReader_binary(path)
        arms = disarms = 0
        while (m := log.recv_match(type="EV")) is not None:
            arms += m.Id == 10
            disarms += m.Id == 11
        check(f"{os.path.basename(path)} holds one arm and its disarm", (arms, disarms) == (1, 1), f"arm={arms} disarm={disarms}")
    for kind in ("FSP", "ICS", "MISW", "MAVC"):
        check(f"dataflash has {kind}", totals.get(kind, 0) > 0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("phase", choices=["flight", "sessions", "contingency"])
    ap.add_argument("--log-dir", required=True)
    ap.add_argument("--session-dir", default=None)
    args = ap.parse_args()

    rclpy.init()
    node = Client()
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    stop = threading.Event()
    threading.Thread(target=route_loop, args=(node, stop), daemon=True).start()
    threading.Thread(target=keepalive_loop, args=(node, stop), daemon=True).start()
    try:
        {"flight": flight, "sessions": sessions, "contingency": contingency}[args.phase](node)
        if node.gw is not None:
            print(f"  gateway status: state={node.gw.state} drops={dict(zip(node.gw.drop_reasons, node.gw.drop_counts))} "
                  f"log_blocks={node.gw.log_blocks_written} gaps={node.gw.log_gaps}")
        time.sleep(2)
        standard_outputs(node)
        flights = 2 if args.phase == "sessions" else 1
        dataflash_coverage(args.log_dir, flights)
        if args.session_dir and args.phase != "contingency":
            session_records(args.session_dir, flights)
    finally:
        stop.set()
        rclpy.try_shutdown()
    failed = [n for n, ok in RESULTS if not ok]
    print("SCENARIO", "OK" if not failed else f"FAILED: {failed}")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
