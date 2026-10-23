#!/bin/bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/rotortm-env.sh"
exec python ${ROTORTM_PROJECT_ROOT}/RotorTM-Python-ROS/experiments/stage1/start_takeoff.py
