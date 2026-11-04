#!/bin/bash
set -e
source /mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码/rotortm-env.sh
label="$1"; port="$2"; matching="$3"; old="$4"
model="${5:-hybrid}"
export ROS_MASTER_URI="http://localhost:$port"
folder="/mnt/c/Users/lenovo/Desktop/空中合力/数据/历史实验记录/圆周稳定性修复/$label"
mkdir -p "$folder"
export ROTORTM_OUTPUT_DIR="$folder"
sourcefile=/root/rotortm_ws/src/RotorTM/rotor_tm_traj/traj/traj.py
if [ "$old" = true ]; then
  cp /mnt/c/Users/lenovo/Desktop/空中合力/历史备份/RotorTM-Python-ROS/rotor_tm_traj/traj/traj.py.before-circle-stability "$folder/trajectory_source.py"
else
  cp "$sourcefile" "$folder/trajectory_source.py"
fi
roslaunch -p "$port" rotor_tm editable_launch.launch rope_model:="$model" ground_start:=false gui:=false trajectory_node:=false match_rope_parameters:="$matching" >"$folder/launch.log" 2>&1 &
scene=$!
python /mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码/RotorTM-Python-ROS/experiments/stage1/trajectory_diagnostic_node.py "$folder/trajectory_source.py" >"$folder/trajectory_node.log" 2>&1 &
reference=$!
trap 'kill -INT "$reference" "$scene" 2>/dev/null || true' EXIT
python /mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码/three_uav_experiment.py >"$folder/mission.log" 2>&1
kill -INT "$reference" "$scene" 2>/dev/null || true
wait "$scene" || true
trap - EXIT
echo "Completed diagnostic $label"