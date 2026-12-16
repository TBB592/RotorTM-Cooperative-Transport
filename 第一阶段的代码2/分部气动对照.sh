#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/noetic/setup.bash
source /root/rotortm_upstream_7c70274c/devel/setup.bash
source /root/rotortm-venv/bin/activate
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
case "$1" in 原速静风|静风|静风同预瞄|风廊|强风) ;; *) echo '选择 原速静风、静风、静风同预瞄、风廊 或 强风'; exit 2;; esac
exec python -u synchronous_transport.py --controller spread_integral --mission mountain \
 --condition local_imu_delay --seed "${2:-6100}" --wind-seed "${3:-7241}" \
 --experiment "参数设置/分部气动$1.json" --output-kind "分部气动/$1"
