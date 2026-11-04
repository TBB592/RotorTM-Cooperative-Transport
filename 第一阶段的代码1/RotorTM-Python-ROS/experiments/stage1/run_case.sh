#!/bin/bash
set -e
source /mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码/rotortm-env.sh
label="$1"; model="$2"; feedback="$3"; port="$4"
export ROS_MASTER_URI="http://localhost:$port"
folder="/mnt/c/Users/lenovo/Desktop/空中合力/数据/历史实验记录/第一阶段验证/$label"
mkdir -p "$folder"
for repeat in 1 2; do
  roslaunch -p "$port" rotor_tm editable_launch.launch rope_model:="$model" ground_start:=false gui:=false match_rope_parameters:=false trajectory_node:=false tension_feedback:="$feedback" >"$folder/launch$repeat.log" 2>&1 &
  scene=$!
  trap 'kill -INT "$scene" 2>/dev/null || true' EXIT
  python /mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码/RotorTM-Python-ROS/experiments/stage1/run_mission.py "$label" "$repeat" >"$folder/mission$repeat.log" 2>&1 || echo "Acceptance failed: inspect $folder/mission$repeat.log"
  kill -INT "$scene" 2>/dev/null || true
  wait "$scene" || true
  trap - EXIT
  echo "Completed $label repeat $repeat"
done