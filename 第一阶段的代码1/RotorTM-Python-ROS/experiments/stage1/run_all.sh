#!/bin/bash
set -e
folder=/mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码/RotorTM-Python-ROS/experiments/stage1
bash "$folder/run_case.sh" ideal_baseline ideal false 11331 & a=$!
bash "$folder/run_case.sh" hybrid_open hybrid false 11332 & b=$!
bash "$folder/run_case.sh" hybrid_feedback hybrid true 11333 & c=$!
wait "$a";wait "$b";wait "$c"
echo "All stage1 cases finished."