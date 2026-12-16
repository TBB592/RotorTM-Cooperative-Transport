#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/noetic/setup.bash
source /root/rotortm_upstream_7c70274c/devel/setup.bash
source /root/rotortm-venv/bin/activate
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$PWD:$PWD/tests:$PYTHONPATH"
export ROS_MASTER_URI=http://127.0.0.1:11433 ROS_IP=127.0.0.1
exec python -u tools/experiments/eq_probe.py "$(cat ../报告/协同抗扰_20261215/参数_$1.json)" "$1"
