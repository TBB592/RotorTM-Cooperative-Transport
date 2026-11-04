#!/bin/bash
set -e
source /mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码/rotortm-env.sh
export ROS_MASTER_URI=http://localhost:11341
folder=/mnt/c/Users/lenovo/Desktop/空中合力/数据/历史实验记录/圆周稳定性修复/trajectory_only
mkdir -p "$folder"
cp /root/rotortm_ws/src/RotorTM/rotor_tm_traj/traj/traj.py "$folder/trajectory_source.py"
roslaunch -p 11341 rotor_tm editable_launch.launch ground_start:=false gui:=false >"$folder/launch.log" 2>&1 &
scene=$!
trap 'kill -INT "$scene" 2>/dev/null || true' EXIT
python /mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码/three_uav_experiment.py >"$folder/mission.log" 2>&1
cp /mnt/c/Users/lenovo/Desktop/空中合力/数据/历史实验记录/改进绳索实验/{trajectory.csv,summary.json} "$folder/"
kill -INT "$scene" 2>/dev/null || true
wait "$scene" || true
trap - EXIT
echo Trajectory-only fix experiment completed