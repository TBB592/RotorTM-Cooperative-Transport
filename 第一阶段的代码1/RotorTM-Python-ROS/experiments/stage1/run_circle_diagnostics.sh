#!/bin/bash
set -e
folder=/mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码/RotorTM-Python-ROS/experiments/stage1
bash "$folder/run_circle_diagnostic.sh" before 11341 false true & a=$!
bash "$folder/run_circle_diagnostic.sh" trajectory_only 11342 false false & b=$!
bash "$folder/run_circle_diagnostic.sh" final 11343 true false & c=$!
wait "$a";wait "$b";wait "$c"
echo All_circle_diagnostics_finished