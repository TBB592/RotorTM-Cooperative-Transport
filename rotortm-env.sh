#!/bin/bash
set -e
export ROTORTM_PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export ROTORTM_DATA_ROOT="${ROTORTM_DATA_ROOT:-$ROTORTM_PROJECT_ROOT/data}"
export ROTORTM_WS="${ROTORTM_WS:-$HOME/rotortm_ws}"
export ROTORTM_VENV="${ROTORTM_VENV:-$HOME/rotortm-venv}"
source /opt/ros/noetic/setup.bash
if [[ -f "$ROTORTM_VENV/bin/activate" ]]; then source "$ROTORTM_VENV/bin/activate"; fi
if [[ ! -f "$ROTORTM_WS/devel/setup.bash" ]]; then echo "Build the ROS workspace first: $ROTORTM_WS" >&2; return 1; fi
source "$ROTORTM_WS/devel/setup.bash"
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11321}"
export ROS_HOSTNAME="${ROS_HOSTNAME:-localhost}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1
mkdir -p "$ROTORTM_DATA_ROOT/原始运行"
