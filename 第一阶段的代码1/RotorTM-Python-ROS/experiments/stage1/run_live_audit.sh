#!/bin/bash
set -e
source /mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码/rotortm-env.sh
root=/mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码
repo="$root/RotorTM-Python-ROS"
folder="$root/../数据/第一阶段真实性核查"
for f in ground_takeoff.py flexible_cables.py flexible_simulation.py cable_geometry.py; do
 cp "$repo/rotor_tm_sim/src/rotor_tm_sim/$f" "/root/rotortm_ws/src/RotorTM/rotor_tm_sim/src/rotor_tm_sim/$f"
done
cp "$repo/rotor_tm_control/src/rotor_tm_control/controller_node.py" /root/rotortm_ws/src/RotorTM/rotor_tm_control/src/rotor_tm_control/controller_node.py
cp "$repo/rotor_tm_config/config/rope_params/hybrid_cables.yaml" /root/rotortm_ws/src/RotorTM/rotor_tm_config/config/rope_params/hybrid_cables.yaml
bash "$root/start-rotortm.sh" >"$folder/ROS_launch.log" 2>&1 &
scene=$!
python "$repo/experiments/stage1/audit_ros_takeoff.py" >"$folder/ROS起飞.log" 2>&1
export ROTORTM_OUTPUT_DIR="$folder/ROS圆周"
python "$root/three_uav_experiment.py" >"$folder/ROS圆周.log" 2>&1
python "$repo/experiments/stage1/audit_realtime.py" 优化后运行速度.json >"$folder/运行速度.log" 2>&1
echo AUDIT_COMPLETE
wait "$scene"
