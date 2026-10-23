#!/bin/bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/../../../rotortm-env.sh"
label="$1"; model="$2"; feedback="$3"; port="$4"
export ROS_MASTER_URI="http://localhost:$port"
folder="${ROTORTM_DATA_ROOT}/历史实验记录/第一阶段验证/$label"
mkdir -p "$folder"
for repeat in 1 2; do
  roslaunch -p "$port" rotor_tm editable_launch.launch rope_model:="$model" ground_start:=false gui:=false match_rope_parameters:=false trajectory_node:=false tension_feedback:="$feedback" >"$folder/launch$repeat.log" 2>&1 &
  scene=$!
  trap 'kill -INT "$scene" 2>/dev/null || true' EXIT
  python ${ROTORTM_PROJECT_ROOT}/RotorTM-Python-ROS/experiments/stage1/run_mission.py "$label" "$repeat" >"$folder/mission$repeat.log" 2>&1 || echo "Acceptance failed: inspect $folder/mission$repeat.log"
  kill -INT "$scene" 2>/dev/null || true
  wait "$scene" || true
  trap - EXIT
  echo "Completed $label repeat $repeat"
done