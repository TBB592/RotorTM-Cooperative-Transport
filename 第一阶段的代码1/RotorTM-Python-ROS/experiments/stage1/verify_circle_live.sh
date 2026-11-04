#!/bin/bash
set -e
source /mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码/rotortm-env.sh
folder=/mnt/c/Users/lenovo/Desktop/空中合力/数据/历史实验记录/圆周稳定性修复
bash /mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码/start-rotortm.sh >"$folder/live_launch.log" 2>&1 &
scene=$!
trap 'kill -INT "$scene" 2>/dev/null || true' EXIT
python /mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码/RotorTM-Python-ROS/experiments/stage1/verify_single_scene.py
export ROTORTM_OUTPUT_DIR="$folder/live_first"
python /mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码/three_uav_experiment.py >"$folder/live_first.log" 2>&1
echo Ground_takeoff_and_first_circle_completed
export ROTORTM_OUTPUT_DIR="$folder/live_repeat"
python /mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码/three_uav_experiment.py >"$folder/live_repeat.log" 2>&1
echo Repeat_circle_completed
trap - EXIT
wait "$scene"