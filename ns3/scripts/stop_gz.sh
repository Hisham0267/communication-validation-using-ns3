#!/usr/bin/env bash
UAVX_HOME=${UAVX_HOME:-/mnt/d/uavx-ns3}
pkill -INT -f "ros2 launch uavx_swarm" ; sleep 3
pkill -x arducopter; pkill -f mavproxy.py; pkill -f micro_ros_agent; pkill -f "gz sim"; pkill -f parameter_bridge
pkill -f uavx-bridge-optimized; pkill -f run_level.sh; sleep 2
pgrep -a -f "arducopter|gz sim|ros2 launch|uavx-bridge" | head
echo stopped
