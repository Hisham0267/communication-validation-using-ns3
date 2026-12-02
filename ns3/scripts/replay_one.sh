#!/usr/bin/env bash
# Replay one Gazebo run packet by packet in ns-3 (same positions, PoIs and disturbances),
# then build the playback page and the NetAnim file.
#   replay_one.sh <run_dir> <bridge_log_prefix> [--netanim]
# Names without a slash are looked up in $UAVX_RUNS (default $UAVX_HOME/gz_runs).
UAVX_HOME=${UAVX_HOME:-/mnt/d/uavx-ns3}
RUNS=${UAVX_RUNS:-$UAVX_HOME/gz_runs}
NS3_DIR=${NS3_DIR:-$UAVX_HOME/ns-3.44}
RUN=$1; BR=$2
[[ "$RUN" == */* ]] || RUN=$RUNS/$RUN
[[ "$BR" == */* ]] || BR=$RUNS/$BR
if [[ $(wc -l < "${BR}_positions.csv" 2>/dev/null || echo 0) -lt 3 ]]; then
  echo "nothing to replay: ns-3 saw no flight in this run"; exit 0
fi
OUT=$UAVX_HOME/gz_replay/$(basename "$RUN"); mkdir -p "$OUT"
S=$NS3_DIR/scratch/uavx-stack
CONV=$(python3 $S/convert_gazebo_ns3.py "$BR" "$RUN" "$OUT/trace")
echo "$CONV" | head -1
CMD=$(echo "$CONV" | tail -1)
ARGS=${CMD#uavx-stack }
T=$(tail -1 "$OUT/trace_positions.csv" | cut -d, -f1)
$NS3_DIR/build/scratch/uavx-stack/ns3.44-uavx-stack-optimized $ARGS --simTime=${T%.*} --viz=1 --anim=1 --tag=gazebo --outDir="$OUT" | tail -1
python3 $S/make_player.py "$OUT"/*_viz.csv "$OUT/player.html" --title "Gazebo SITL run $(basename "$RUN"), replayed in ns-3" | tail -1
echo "NetAnim file: $(ls "$OUT"/*_anim.xml)   routing tables: $(ls "$OUT"/*_routes.xml 2>/dev/null)"
if [[ "${3:-}" == "--netanim" ]]; then
  NETANIM=${UAVX_NETANIM:-$UAVX_HOME/netanim-3.109/build/bin/netanim}
  [[ -x "$NETANIM" ]] && setsid "$NETANIM" "$(ls "$OUT"/*_anim.xml)" >/dev/null 2>&1 &
fi
