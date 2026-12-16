#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/noetic/setup.bash
source /root/rotortm_upstream_7c70274c/devel/setup.bash
source /root/rotortm-venv/bin/activate
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$PWD:$PWD/tests:$PYTHONPATH"
python -m unittest -v test_equilibrium test_margin test_reserve_tracking test_blind_transport test_week2_trials test_cable_damping test_tension_feedback test_mountain_feedback test_system_air test_mountain_realism test_wind_preview test_native_inner_force 2>&1 | tee '../报告/协同抗扰_20261215/原生回归测试.txt' | tail -15
