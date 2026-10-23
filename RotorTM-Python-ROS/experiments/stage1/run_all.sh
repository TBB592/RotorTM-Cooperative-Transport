#!/bin/bash
set -e
folder=${ROTORTM_PROJECT_ROOT}/RotorTM-Python-ROS/experiments/stage1
bash "$folder/run_case.sh" ideal_baseline ideal false 11331 & a=$!
bash "$folder/run_case.sh" hybrid_open hybrid false 11332 & b=$!
bash "$folder/run_case.sh" hybrid_feedback hybrid true 11333 & c=$!
wait "$a";wait "$b";wait "$c"
echo "All stage1 cases finished."