#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/noetic/setup.bash
source /root/rotortm_upstream_7c70274c/devel/setup.bash
source /root/rotortm-venv/bin/activate
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
case "$1" in 95|90|85) ;; *) echo "选择 95、90 或 85"; exit 2;; esac
python -u synchronous_transport.py --controller spread_integral --mission mountain \
  --condition local_imu_delay --seed 6100 --wind-seed 7241 \
  --experiment "参数设置/推力敏感性$1.json" --output-kind "推力敏感性/可用$1"
