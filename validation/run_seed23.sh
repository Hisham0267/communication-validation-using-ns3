#!/usr/bin/env bash
# Communication validation: GC1, seed 23, run twice - once with the team's internal radio model,
# once with ns-3 as the radio - then compare the two referee summaries.
#
#   bash validation/run_seed23.sh mil              # model-in-the-loop (real swarm nodes, no Gazebo), ~2 min per run
#   bash validation/run_seed23.sh gazebo           # full Gazebo + ArduPilot SITL, headless (long, heavy: 14 SITLs)
#   bash validation/run_seed23.sh both
#
# Options (after the mode):
#   --disturb      also replay the seed-23 disturbance schedule (2 UAV failures, BER, packet loss,
#                  emergency PoI, comm outage: validation/s23_disturbances.json)
#   --realtime     Gazebo only: the GC1 practice profile (run_level.sh --realtime)
#   --seed N       another seed (default 23)
#
# Results: $UAVX_RUNS/validation_<time>/ with comparison_<mode>.md (exit code 1 if ns-3 differs).
# Inside the Docker image everything is already in place; on a host, set NS3_DIR to an ns-3.44
# tree where ns3/scripts/install.sh has built uavx-bridge.
set -uo pipefail
MODE="${1:-mil}"; shift || true
DISTURB=false; REALTIME=""; SEED=23
while [[ $# -gt 0 ]]; do
  case "$1" in
    --disturb) DISTURB=true ;;
    --realtime) REALTIME="--realtime" ;;
    --seed) SEED="${2:?}"; shift ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NS3_DIR="${NS3_DIR:-/opt/ns-3.44}"
BRIDGE="${UAVX_NS3_BRIDGE:-$NS3_DIR/build/scratch/uavx-bridge/ns3.44-uavx-bridge-optimized}"
RUNS="${UAVX_RUNS:-$HOME/uavx_runs}"
OUT="$RUNS/validation_s${SEED}_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
[[ -x "$BRIDGE" ]] || { echo "no ns-3 uavx-bridge at $BRIDGE (set NS3_DIR or UAVX_NS3_BRIDGE)" >&2; exit 1; }
SCHED="$REPO/validation/s23_disturbances.json"
TAG="seed${SEED}"; [[ "$DISTURB" == true ]] && TAG="${TAG}_disturbed"
echo "UAV-X communication validation, $TAG -> $OUT"
RC=0

start_bridge() {   # $1 = log prefix
  pkill -f uavx-bridge-optimized 2>/dev/null; sleep 0.5
  "$BRIDGE" --port=5577 --log="$1" > "$1.out" 2>&1 &
  BRIDGE_PID=$!
  for _ in $(seq 50); do (exec 3<>/dev/tcp/127.0.0.1/5577) 2>/dev/null && return 0; sleep 0.2; done
  echo "ns-3 bridge did not start, see $1.out" >&2; return 1
}

run_mil() {
  local d='[]'
  [[ "$DISTURB" == true ]] && d="$(cat "$SCHED")"
  cd "$REPO/ros2/src/uavx_swarm"
  echo "== model-in-the-loop, internal radio"
  UAVX_RADIO_BACKEND=internal python3 tools/model_loop/run.py --scenario gc1 --seed "$SEED" --disturb "$d" \
    --label "internal_$TAG" --out "$OUT/mil_internal" > "$OUT/mil_internal.log" 2>&1 || true
  tail -n 2 "$OUT/mil_internal.log"
  echo "== model-in-the-loop, ns-3 radio"
  start_bridge "$OUT/mil_ns3_bridge" || return 1
  UAVX_RADIO_BACKEND=ns3 UAVX_NS3_ENDPOINT=127.0.0.1:5577 python3 tools/model_loop/run.py --scenario gc1 --seed "$SEED" \
    --disturb "$d" --label "ns3_$TAG" --out "$OUT/mil_ns3" > "$OUT/mil_ns3.log" 2>&1 || true
  kill "$BRIDGE_PID" 2>/dev/null
  tail -n 2 "$OUT/mil_ns3.log"
  cd "$REPO"
  python3 validation/compare_runs.py "$OUT/mil_internal" "$OUT/mil_ns3" --md "$OUT/comparison_mil.md" > /dev/null || RC=1
  head -n 3 "$OUT/comparison_mil.md"
}

gz_run() {   # $1 = label, rest = run_level.sh options; prints the run directory
  local label=$1; shift
  local before; before=$(ls -d "$RUNS"/gc1* 2>/dev/null | sort | tail -n 1)
  local runner=(bash "$REPO/ros2/run_level.sh" gc1 --seed "$SEED" --no-pov $REALTIME "$@")
  if [[ "${UAVX_HEADLESS_RENDERING:-false}" != true ]] && command -v xvfb-run >/dev/null && [[ -z "${DISPLAY:-}" ]]; then
    runner=(xvfb-run -a -s "-screen 0 1280x720x24" "${runner[@]}")
  fi
  local inj=""
  if [[ "$DISTURB" == true ]]; then
    python3 "$REPO/ros2/src/uavx_swarm/tools/replay_s23_disturbances.py" > "$OUT/gz_${label}_inject.log" 2>&1 &
    inj=$!
  fi
  UAVX_RUNS="$RUNS" "${runner[@]}" > "$OUT/gz_${label}.log" 2>&1 || true
  [[ -n "$inj" ]] && kill "$inj" 2>/dev/null
  local after; after=$(ls -d "$RUNS"/gc1* 2>/dev/null | sort | tail -n 1)
  [[ "$after" != "$before" ]] && ln -sfn "$after" "$OUT/gz_${label}"
  tail -n 3 "$OUT/gz_${label}.log"
}

run_gazebo() {
  echo "== Gazebo SITL, internal radio"
  UAVX_RADIO_BACKEND=internal gz_run internal --no-ns3
  echo "== Gazebo SITL, ns-3 radio (run_level.sh starts the bridge itself)"
  UAVX_RADIO_BACKEND=ns3 UAVX_NS3_BRIDGE="$BRIDGE" NS3_DIR="$NS3_DIR" UAVX_NS3_VIEW=0 gz_run ns3
  if [[ -f "$OUT/gz_internal/summary.json" && -f "$OUT/gz_ns3/summary.json" ]]; then
    python3 "$REPO/validation/compare_runs.py" "$OUT/gz_internal" "$OUT/gz_ns3" --md "$OUT/comparison_gazebo.md" > /dev/null || RC=1
    head -n 3 "$OUT/comparison_gazebo.md"
  else
    echo "a Gazebo run left no summary.json - see $OUT/gz_*.log"; RC=1
  fi
}

case "$MODE" in
  mil) run_mil ;;
  gazebo) run_gazebo ;;
  both) run_mil; run_gazebo ;;
  *) echo "mode is mil, gazebo or both" >&2; exit 2 ;;
esac
echo "results: $OUT"
exit $RC
