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

## Recording and replay

### What is recorded

The gateway writes four records, each under a directory set in the config.
The defaults are under `/var/lib/autopilot-gateway/`. The anixpkgs drone
configuration puts them under the drone's log root, `/data/drone/logs/`
(`autopilot-gateway/` and `sessions/`).

| Record | Path (config key) | Contents | When |
| --- | --- | --- | --- |
| Decision log | `copper/<UTC start>.copper` (`copper_log_dir`) | Every 200 Hz cycle: the inputs it drained (autopilot messages, ROS 2 requests and topics, ground-station observations) with the cycle time, and every effect it produced. It is the input to replay. | Always, one log per run. A restart starts a new log. At startup the oldest runs are deleted until the directory fits in `copper_log_keep_bytes` (default 2 GiB). Each log is written in 64 MiB slabs (`<UTC start>_<n>.copper`); `<UTC start>.copper` links to the first. |
| Autopilot DataFlash | `dataflash/<UTC start>_<n>.bin` (`log_dir`) | The autopilot's own log, streamed over MAVLink. It includes the link records `FSP`/`FSPH` (every flat setpoint received, including rejected ones), `ICS` (controller status sent), `MISW` (mission items written) and `MAVC` (commands). | Under `[core] log_mode`. With `while_armed` (the default), each arming session gets its own file; the next file starts 20 s after a disarm (`log_rotate_delay_ms`), past ArduPilot's 15 s of post-disarm logging. `always` keeps one file per connection; `off` streams nothing. Needs the MAVLink bit in the autopilot's `LOG_BACKEND_TYPE`. |
| Flight sessions | `sessions/<UTC arming>.json` (`session_dir`) | One record per arming session: `id`, `armed_utc`, `disarmed_utc` (null while flying) and `closed_by` (`disarm` or `shutdown`). A link loss counts as a disarm. Log-collection tools use these windows to select every service's files for a flight. | Always. |
| Link log | `tlog/<UTC start>_<n>.tlog` (`link_log_dir`) | Every frame on the autopilot link, both directions, with UTC receive and send times: a standard `.tlog` for pymavlink and MAVExplorer. DataFlash blocks are left out unless `link_log_data_blocks = true`. | Only with `link_log_enabled = true` (default off). A new file starts at every arming edge. |

The gateway closes them cleanly on SIGTERM (`systemctl stop`
autopilot-gateway): it ends the DataFlash session and flushes the decision
log. A log cut short by a crash or power loss stays readable up to its last
complete cycle.

On an anixpkgs drone, pull a flight with `drone-logs pull <host>`. It
copies the session's files from every service (these records, the ROS 2 bag,
the autopilot's own log) and the gateway configuration in use; see the drone
SITL README in anixpkgs, `pkgs/nixos/sitl-envs/README.md`. Elsewhere, copy
the directories, for example `rsync -a host:/var/lib/autopilot-gateway/ ./run/`.

### Replay

Replay feeds every recorded cycle, in order, through a fresh decision state
machine and compares its effects with the recorded ones:

```sh
autopilot-gateway --replay copper/20261208T043352Z.copper gateway.toml
```

Give replay the run's name, `<UTC start>.copper`, not one of its slabs; it
reads the slabs itself, so the name need not exist as a file (a pulled log
has only the slabs). Pass the configuration the run used. Only its `[core]` settings matter, and
different settings make the decisions diverge. On an anixpkgs machine the
config is the TOML file named in the service's command line
(`systemctl cat autopilot-gateway`). Replay needs no autopilot, ROS 2 graph
or network. It prints a report and exits non-zero on divergence or a gap in
the cycle sequence:

```
replayed 21237 cycle(s): GateReport { steps: 21237, divergent: 0, first_divergence: None, id_gaps: [] }
```

`divergent: 0` means the recorded decisions follow from the recorded inputs
and the code. If it is non-zero, `first_divergence` names the first cycle
that differs. The usual causes are a configuration that differs from the
run's, or a gateway built from different code than the one that recorded
the log.

### Inspecting a run

`--dump` prints every recorded event and effect except the periodic
telemetry (positions, attitude, heartbeats, setpoint stream). Each line
shows the cycle time in seconds since the gateway started, the cycle id,
and the direction:

```sh
autopilot-gateway --dump copper/20261208T043352Z.copper | less
autopilot-gateway --dump copper/20261208T043352Z.copper | grep Command                       # commands and results
autopilot-gateway --dump copper/20261208T043352Z.copper | grep -E 'Mission|ContingencyRoute'  # route uploads
```

```
    20.195   4039 out MissionCount { count: 67 }
    20.200   4040 in  MissionRequest { seq: 0 }
```

The DataFlash `.bin` and `.tlog` files open in the usual ArduPilot tools,
for example `mavlogdump.py --types FSP,ICS,MISW,MAVC <file>.bin` or
MAVExplorer. The `.bin` covers the autopilot's side of every setpoint,
command and mission write. With the link log enabled, the `.tlog` adds the
gateway's send time of each frame; the setpoint `seq` and the gateway's
`TIMESYNC` exchanges join the two.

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
the route home. All three then check the streamed DataFlash log for the
setpoint, controller-status, mission-write and command records, and replay
the run's decision log.
