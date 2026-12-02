#!/usr/bin/env bash
# Experiment matrix for the team's own stack (uavx-stack). Run from the ns-3 root after
#   ./ns3 build uavx-stack
# Usage: scratch/uavx-stack/run_stack_experiments.sh [seeds] [parallel jobs]
set -euo pipefail
SEEDS=${1:-10}
JOBS=${2:-$(nproc)}
BIN=$(ls build/scratch/uavx-stack/*uavx-stack* | head -1)
OUT=${OUT:-uavx-stack-results}
rm -rf "$OUT"; mkdir -p "$OUT"
jobs_file=$(mktemp)
add() { echo "$BIN --outDir=$OUT $*" >> "$jobs_file"; }

for s in $(seq 1 "$SEEDS"); do
  add --tag=clean --seed=$s
  add --tag=clean_nooracle --seed=$s --linkOracle=0
  # relay failure 1 s before a PoI is detected (middle relay of that PoI's chain)
  add --tag=kill_T1 --seed=$s --killBeforePoi=1
  add --tag=kill_T1_fixed --seed=$s --killBeforePoi=1 --assign=fixed
  add --tag=kill_T10 --seed=$s --killBeforePoi=0
  # 15 s radio outage of a mid-chain relay while T10 is being reported
  add --tag=outage --seed=$s --outageUav=7 --outageStart=135 --outageDur=15
  # bit errors on every frame
  for b in 1e-5 1e-4 3e-4; do add --tag=ber --seed=$s --ber=$b; done
done
echo "$(wc -l < "$jobs_file") runs, $JOBS in parallel"
sh -c "$(head -1 "$jobs_file") > /dev/null"
tail -n +2 "$jobs_file" | xargs -P "$JOBS" -I{} sh -c '{} > /dev/null'
rm -f "$jobs_file"
echo "done -> $OUT/summary.csv"
