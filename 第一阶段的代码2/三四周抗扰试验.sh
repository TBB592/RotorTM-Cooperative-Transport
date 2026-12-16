#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
params=("$@")
set --
source /opt/ros/noetic/setup.bash
source /root/rotortm_upstream_7c70274c/devel/setup.bash
source /root/rotortm-venv/bin/activate
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
exec python -u tools/experiments/reserve_trials.py "${params[@]}"
