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

- `third_party/mavlink`: the MAVLink message definitions the firmware is
  built from (including the `FLAT_SETPOINT` and `INDI_CONTROLLER_STATUS`
  messages); `build.rs` generates the Rust dialect from them.
- `sitl/`: an end-to-end scenario against ArduPilot SITL.

## Build and test

```sh
git submodule update --init
nix-shell shell.nix --run "cargo test --workspace && cargo build"
```

`shell.nix` provides Rust 1.95 (cu29 requires it), ROS 2 Jazzy with the
interface package, and libclang for the ROS 2 bindings.
`cargo test -p gateway-core` needs only Rust.

## Run

```sh
autopilot-gateway [CONFIG.toml]
```

Every key is optional; see `crates/gateway/src/settings.rs` for the
transport settings and `crates/gateway-core/src/config.rs` for the decision
settings (under `[core]`). The autopilot needs `MAV_GCS_SYSID 245`,
`FS_GCS_ENABLE 6`, `FS_GCS_TIMEOUT 5`, and the MAVLink bit in
`LOG_BACKEND_TYPE` for the DataFlash stream.

Recorded runs can be checked and inspected offline:

```sh
autopilot-gateway --replay COPPER_LOG [CONFIG.toml]   # re-decide every cycle and compare
autopilot-gateway --dump COPPER_LOG                    # recorded events and effects
```

## SITL scenario

```sh
nix-shell sitl/shell.nix --run \
  "sitl/run.sh ARDUCOPTER_SITL_BIN COPTER_PARM OUT_DIR [flight|sessions|contingency]"
```

`flight` takes the lease, uploads a route, arms, takes off, engages the
custom controller, streams flat setpoints on a circle, checks that a disarm in
flight is refused and lands. `sessions` flies twice and checks that each
arming session has its own complete DataFlash file. `contingency` stops publishing routes in flight
and checks that the gateway withholds its heartbeat and the autopilot flies
the route home. Both then check the streamed DataFlash log for the
setpoint, controller-status, mission-write and command records, and run the
replay gate over the copper log.
