#!/bin/bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/../../../rotortm-env.sh"
root="$ROTORTM_PROJECT_ROOT"
repo="$root/RotorTM-Python-ROS"
folder="$ROTORTM_DATA_ROOT/第一阶段真实性核查"
mkdir -p "$folder"
bash "$root/start-rotortm.sh" >"$folder/ROS_launch.log" 2>&1 &
scene=$!
python "$repo/experiments/stage1/audit_ros_takeoff.py" >"$folder/ROS起飞.log" 2>&1
export ROTORTM_OUTPUT_DIR="$folder/ROS圆周"
python "$root/three_uav_experiment.py" >"$folder/ROS圆周.log" 2>&1
python "$repo/experiments/stage1/audit_realtime.py" 优化后运行速度.json >"$folder/运行速度.log" 2>&1
echo AUDIT_COMPLETE
wait "$scene"
