#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/noetic/setup.bash
source /root/rotortm_upstream_7c70274c/devel/setup.bash
source /root/rotortm-venv/bin/activate
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
rc=0
for variant in 仅重定时对照 风区预瞄候选 预瞄载荷反馈 预瞄增强反馈; do
    python -u synchronous_transport.py --controller spread_integral --mission mountain \
        --condition local_imu_delay --seed "${1:-6100}" --wind-seed "${2:-7241}" \
        --experiment "参数设置/$variant.json" --output-kind "风区预瞄验证/$variant" || rc=1
done
exit "$rc"
