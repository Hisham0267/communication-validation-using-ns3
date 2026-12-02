#!/usr/bin/env bash
# Run one UAV-X level end to end and print its verdict.
#
#   bash ros2/run_level.sh 0                  # bench check
#   bash ros2/run_level.sh 4 --gui            # two UAVs + radio, with the Gazebo window
#   bash ros2/run_level.sh demo3d --seed 42   # 3-D town; inject disturbances from the console
#   bash ros2/run_level.sh my.yaml            # any scenario file
#   bash ros2/run_level.sh gc1 --realtime --seed 42 --no-pov   # 14 UAVs, 4 ms practice physics
#   bash ros2/run_level.sh gc1 --realtime --r-comm 60          # R_COMM changed for one run
#
# Each run gets a fresh directory (~/uavx_runs/<name>_<time>/): ArduPilot eeprom and
# logs, launch.log, events.jsonl, timeseries.csv, packets.csv, images/, map3d.png,
# map2d.png and summary.json.
set -uo pipefail

LEVEL="${1:?usage: run_level.sh <0-5 | scenario name | scenario.yaml> [--gui] [--no-pov] [--seed N] [--realtime] [--spare] [--r-comm M]}"
shift
case "$LEVEL" in 05|level05) LEVEL=5 ;; esac
GUI=false
POV=true
REALTIME=false
SPARE=false
SEED=-1
RCOMM=""
NS3=true
while [[ $# -gt 0 ]]; do
  case "$1" in
    --gui) GUI=true ;;
    --realtime) REALTIME=true ;;
    --spare) SPARE=true ;;
    --no-pov) POV=false ;;      # skip the drone point-of-view window
    --seed) SEED="${2:?--seed needs a number}"; shift ;;
    --r-comm) RCOMM="${2:?--r-comm needs a range in metres}"; shift ;;   # R_COMM for this run
    --no-ns3) NS3=false ;;      # do not start the ns-3 radio / live view, use radio_backend from the scenario
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
if [[ -n "$RCOMM" ]]; then
  [[ "$RCOMM" =~ ^[0-9]+([.][0-9]+)?$ ]] || { echo "--r-comm needs a number of metres" >&2; exit 2; }
  export R_COMM="$RCOMM"        # every node reads it (radio_model.load_radio_params)
fi

WS="${UAVX_WS:-$HOME/uavx_ws}"
set +u
source "${ARDU_ENV:-$HOME/ardu_ws/env.sh}"
source "$WS/install/setup.bash"
set -u

# Fail fast on a missing package, a busy port or a world file Gazebo would reject.
if [[ "${UAVX_SKIP_PREFLIGHT:-0}" != "1" ]]; then
  PRE_SCENARIO="$LEVEL"; [[ "$LEVEL" =~ ^[0-9]+$ ]] && PRE_SCENARIO="level$LEVEL"
  bash "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/preflight.sh" "$PRE_SCENARIO" || {
    echo "preflight failed - fix the FAIL lines, or UAVX_SKIP_PREFLIGHT=1 to run anyway" >&2; exit 1; }
fi

if [[ "$LEVEL" =~ ^[0-9]+$ ]]; then SCENARIO="level$LEVEL"; NAME="level$LEVEL"
elif [[ -f "$LEVEL" ]]; then SCENARIO="$(realpath "$LEVEL")"; NAME="$(basename "$LEVEL" .yaml)"
else SCENARIO="$LEVEL"; NAME="$LEVEL"; fi           # a scenario in uavx_swarm/config
if [[ "$REALTIME" == true ]]; then
  [[ "$SCENARIO" == level5 || "$SCENARIO" == gc1 ]] || {
    echo "--realtime is a Level 5 or GC1 practice configuration" >&2; exit 2; }
  NAME="${NAME}_practice"
fi
if [[ "$SPARE" == true && ( "$REALTIME" != true || "$SCENARIO" != level5 ) ]]; then
  echo "--spare requires Level 5 --realtime practice" >&2
  exit 2
fi
[[ -n "${R_COMM:-}" ]] && NAME="${NAME}_r${R_COMM%.*}"
RUN_DIR="${UAVX_RUNS:-$HOME/uavx_runs}/${NAME}_$(date +%Y%m%d_%H%M%S)"   # UAVX_RUNS: put runs on another disk
mkdir -p "$RUN_DIR"
cd "$RUN_DIR"

# Leftovers from an interrupted run would steal the SITL / MAVLink ports.
pkill -x arducopter 2>/dev/null; pkill -f mavproxy.py 2>/dev/null; pkill -f micro_ros_agent 2>/dev/null
pkill -f "gz sim" 2>/dev/null; pkill -f parameter_bridge 2>/dev/null; sleep 1

echo "UAV-X $NAME -> $RUN_DIR"

# ---- ns-3 radio: start the uavx-bridge and open the live ns-3 view, whatever is being run.
# The drone count and the disturbances come from this run: radio_net sends every node's Gazebo
# position and every control-panel disturbance to ns-3. Skip with --no-ns3 or UAVX_RADIO_BACKEND=internal.
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
UAVX_HOME="${UAVX_HOME:-/mnt/d/uavx-ns3}"
NS3_DIR="${NS3_DIR:-$UAVX_HOME/ns-3.44}"
NS3_BRIDGE="${UAVX_NS3_BRIDGE:-$NS3_DIR/build/scratch/uavx-bridge/ns3.44-uavx-bridge-optimized}"
BRIDGE_PID=""; BRIDGE_LOG=""
if [[ "$NS3" == true && "${UAVX_RADIO_BACKEND:-ns3}" == ns3 && -x "$NS3_BRIDGE" ]]; then
  export UAVX_RADIO_BACKEND=ns3
  export UAVX_NS3_ENDPOINT="${UAVX_NS3_ENDPOINT:-127.0.0.1:5577}"
  pkill -f uavx-bridge-optimized 2>/dev/null; sleep 0.5
  BRIDGE_LOG="$(dirname "$RUN_DIR")/ns3bridge_$(basename "$RUN_DIR")"
  "$NS3_BRIDGE" --port="${UAVX_NS3_ENDPOINT##*:}" --log="$BRIDGE_LOG" > "$BRIDGE_LOG.out" 2>&1 &
  BRIDGE_PID=$!
  sleep 1
  echo "ns-3 radio: uavx-bridge pid $BRIDGE_PID (log $BRIDGE_LOG.out)"
  # tell the live view which run to follow (it may live outside $UAVX_HOME/gz_runs)
  mkdir -p "$UAVX_HOME/gz_runs"
  printf '{"run_dir": "%s", "bridge_log": "%s"}\n' "$(wslpath -w "$RUN_DIR" 2>/dev/null || echo "$RUN_DIR")" \
    "$(wslpath -w "$BRIDGE_LOG" 2>/dev/null || echo "$BRIDGE_LOG")" | sed 's/\\/\\\\/g' > "$UAVX_HOME/gz_runs/current_run.json"
  # live ns-3 view in a new browser tab (UAV-X Lab on Windows); UAVX_NS3_VIEW=0 to skip
  if [[ "${UAVX_NS3_VIEW:-1}" == 1 ]] && command -v powershell.exe >/dev/null; then
    LAB_WIN="$(wslpath -w "${UAVX_LAB_DIR:-$UAVX_HOME/lab}" 2>/dev/null)"
    powershell.exe -NoProfile -Command "
      try { Invoke-WebRequest -UseBasicParsing http://127.0.0.1:8770/live/state -TimeoutSec 2 | Out-Null }
      catch { Start-Process -WindowStyle Minimized python -ArgumentList 'server.py','--no-browser' -WorkingDirectory '$LAB_WIN'; Start-Sleep 3 }
      Start-Process 'http://127.0.0.1:8770/live.html'" >/dev/null 2>&1 &
    echo "ns-3 live view: http://127.0.0.1:8770/live.html"
  fi
elif [[ "$NS3" == true && "${UAVX_RADIO_BACKEND:-ns3}" == ns3 ]]; then
  echo "ns-3 radio: no uavx-bridge at $NS3_BRIDGE (build it with ns3/scripts/install.sh) - using the scenario's radio_backend"
fi
START=$(date +%s)
setsid ros2 launch uavx_swarm uavx.launch.py scenario:="$SCENARIO" gui:="$GUI" pov:="$POV" \
  headless_rendering:="${UAVX_HEADLESS_RENDERING:-false}" realtime_practice:="$REALTIME" practice_spare:="$SPARE" run_dir:="$RUN_DIR" seed:="$SEED" \
  > "$RUN_DIR/launch.log" 2>&1 &
LAUNCH_PID=$!
trap 'kill -INT -- -$LAUNCH_PID 2>/dev/null' INT TERM
# Live view of the level's own nodes (the simulator's output stays in launch.log).
tail ---disable-inotify -n +1 -f "$RUN_DIR/launch.log" --pid=$LAUNCH_PID \
  | tee "${UAVX_LIVE_LOG:-/dev/null}" \
  | grep --line-buffered -E "UAV-X|RuntimeError|\[ERROR\]|\[(bench_check|companion|gcs|radio_net|scenario_manager|mission_monitor|poi_detector)" \
  | sed -u -E 's/\x1b\[[0-9;]*m//g' &
wait $LAUNCH_PID
sleep 2
# make sure nothing is left behind
kill -TERM -- -$LAUNCH_PID 2>/dev/null; sleep 2; kill -KILL -- -$LAUNCH_PID 2>/dev/null
pkill -x arducopter 2>/dev/null; pkill -f mavproxy.py 2>/dev/null; pkill -f micro_ros_agent 2>/dev/null
pkill -f "gz sim" 2>/dev/null
if [[ -n "$BRIDGE_PID" ]]; then
  kill "$BRIDGE_PID" 2>/dev/null
  # replay the whole run packet by packet in ns-3 (same positions, PoIs, disturbances) and open
  # it in NetAnim; UAVX_NS3_NETANIM=0 to skip
  REPLAY="$REPO/ns3/scripts/replay_one.sh"; [[ -f "$REPLAY" ]] || REPLAY="$UAVX_HOME/replay_one.sh"
  if [[ "${UAVX_NS3_NETANIM:-1}" == 1 && -f "$REPLAY" && -f "${BRIDGE_LOG}_positions.csv" ]]; then
    echo "ns-3: replaying the run packet by packet for NetAnim..."
    UAVX_HOME="$UAVX_HOME" NS3_DIR="$NS3_DIR" bash "$REPLAY" "$RUN_DIR" "$BRIDGE_LOG" --netanim 2>&1 | sed 's/^/  ns-3: /'
  fi
fi

echo
echo "wall time: $(( $(date +%s) - START )) s   run dir: $RUN_DIR"
if [[ -f "$RUN_DIR/summary.json" ]]; then
  python3 - "$RUN_DIR/summary.json" <<'PY'
import json, sys
s = json.load(open(sys.argv[1]))
print(f"LEVEL {s.get('level')} {s.get('name')}: {'PASS' if s.get('pass') else 'FAIL'}")
for c in s.get("results", s.get("criteria", [])):
    print(f"  {'PASS' if c['pass'] else 'FAIL'}  {c['check']:<34} {c.get('value')}")
PY
  python3 -c "import json,sys; sys.exit(0 if json.load(open('$RUN_DIR/summary.json')).get('pass') else 1)"
else
  echo "no summary.json - see $RUN_DIR/launch.log"
  exit 1
fi
