#!/usr/bin/env bash
# Runs one SITL scenario through the gateway.
#   sitl/run.sh ARDUCOPTER_BIN COPTER_PARM OUT_DIR [flight|sessions|contingency]
# ARDUCOPTER_BIN is a SITL build of the firmware branch with the gateway link;
# COPTER_PARM is ArduPilot's Tools/autotest/default_params/copter.parm.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
arducopter=$1 copter_parm=$2 out=$3 phase=${4:-flight}
gateway=${GATEWAY_BIN:-$here/../target/debug/autopilot-gateway}

rm -rf "$out" && mkdir -p "$out/sitl" "$out/dataflash" "$out/copper"
cat >"$out/sitl/extra.parm" <<EOF
FRAME_CLASS 1
FRAME_TYPE 1
CC_TYPE 3
CC_AXIS_MASK 7
CC3_OUTER_EN 1
CC3_B_THR_EN 0
MAV_GCS_SYSID 245
FS_GCS_ENABLE 6
FS_GCS_TIMEOUT 5
LOG_BACKEND_TYPE 3
EOF
cat >"$out/gateway.toml" <<EOF
autopilot_endpoint = "tcp:127.0.0.1:5760"
gcs_endpoint = "udp:127.0.0.1:14550"
log_dir = "$out/dataflash"
copper_log_dir = "$out/copper"
session_dir = "$out/sessions"
link_log_enabled = ${LINK_LOG:-false}
link_log_dir = "$out/tlog"
[core]
route_source = "any"
EOF

pids=()
cleanup() { for p in "${pids[@]}"; do kill "$p" 2>/dev/null || true; done; wait 2>/dev/null || true; }
trap cleanup EXIT

(cd "$out/sitl" && exec "$arducopter" --model quad --speedup 1 -I0 \
    --home -35.363262,149.165237,584,0 --defaults "$copter_parm,$out/sitl/extra.parm" >sitl.log 2>&1) &
pids+=($!)
sleep 2
"$gateway" "$out/gateway.toml" >"$out/gateway.log" 2>&1 &
pids+=($!)
gw=$!

status=0
timeout 600 python3 "$here/scenario.py" "$phase" --log-dir "$out/dataflash" --session-dir "$out/sessions" | tee "$out/scenario.log" || status=$?
kill -TERM "$gw" 2>/dev/null || true
wait "$gw" 2>/dev/null || true
"$gateway" --replay "$(ls "$out"/copper/*Z.copper | tail -1)" "$out/gateway.toml" | tee "$out/replay.log" || status=1
exit $status
