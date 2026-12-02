#!/usr/bin/env bash
# Gazebo SITL run of the UAV-X code with ns-3 as the radio channel.
#   bash gz_ns3_run.sh <level|scenario> [run_level.sh options...]
# run_level.sh itself starts the ns-3 bridge, opens the live ns-3 view and, after the run,
# replays it in ns-3 and opens NetAnim. This wrapper only sets this PC's paths.
LEVEL=${1:-4}; shift
export UAVX_HOME=${UAVX_HOME:-/mnt/d/uavx-ns3}
export UAVX_WS=${UAVX_WS:-$UAVX_HOME/uavx_ws}
export UAVX_RUNS=${UAVX_RUNS:-$UAVX_HOME/gz_runs}
export UAVX_RADIO_BACKEND=ns3
# ~/.local has numpy 2.2 + a broken opencv-python 5.0 that shadow Ubuntu's numpy 1.21 / OpenCV 4.5
export PYTHONPATH=/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}
# keep ROS logs off C: (WSL's disk file lives on C:)
export ROS_LOG_DIR=${ROS_LOG_DIR:-$UAVX_HOME/ros_logs}
mkdir -p $UAVX_RUNS $ROS_LOG_DIR
exec bash ${UAVX_REPO:-$UAVX_HOME/UAVX_PROJECT_S2}/ros2/run_level.sh $LEVEL "$@"
