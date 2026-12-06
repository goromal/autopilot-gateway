# autopilot-gateway

The single process on the mission computer that talks to the autopilot. It
speaks MAVLink to ArduPilot and ROS 2 to every other mission-computer
service, relays MAVLink to a ground station, records the autopilot's DataFlash
log, keeps a contingency route on board, and owns the mission-computer
heartbeat that the autopilot's failsafe watches.

Design and acceptance scenarios:
[goromal/designs, `drone/autopilot-gateway/`](https://andrewtorgesen.com/designs/).

- `crates/gateway-core`: the decision logic, built on
  [msrs](https://github.com/goromal/msrs). It is pure (no I/O, no clock), so
  every decision replays from the copper log.
- `crates/gateway`: the MAVLink and ROS 2 transports and the daemon.
- `interfaces/autopilot_gateway_interfaces`: the ROS 2 messages and services.

Build environment: Rust 1.95 (cu29 requires it) and ROS 2 Jazzy for the
daemon. `cargo test -p gateway-core` needs only Rust.
