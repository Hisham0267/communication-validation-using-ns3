#!/usr/bin/env bash
# Copy the UAV-X ns-3 programs into an ns-3.44 tree and build them.
#   NS3_DIR=~/ns-3.44 bash ns3/scripts/install.sh
# Needs ns-3.44 already downloaded and configured (./ns3 configure --build-profile=optimized).
set -e
HERE=$(cd "$(dirname "$0")/.." && pwd)
UAVX_HOME=${UAVX_HOME:-/mnt/d/uavx-ns3}
NS3_DIR=${NS3_DIR:-$UAVX_HOME/ns-3.44}
[ -x "$NS3_DIR/ns3" ] || { echo "ns-3 not found at $NS3_DIR (set NS3_DIR)"; exit 1; }
mkdir -p "$NS3_DIR/scratch/uavx-bridge" "$NS3_DIR/scratch/uavx-stack"
cp "$HERE/bridge/uavx-bridge.cc" "$NS3_DIR/scratch/uavx-bridge/"
cp "$HERE"/stack/* "$NS3_DIR/scratch/uavx-stack/"
cp "$HERE"/scripts/gz_ns3_run.sh "$HERE"/scripts/replay_one.sh "$HERE"/scripts/stop_gz.sh "$UAVX_HOME/" 2>/dev/null || true
cd "$NS3_DIR"
./ns3 build uavx-bridge uavx-stack
echo "built: $NS3_DIR/build/scratch/uavx-bridge and uavx-stack"
