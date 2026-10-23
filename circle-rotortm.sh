#!/bin/bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/rotortm-env.sh"
exec python3 "${ROTORTM_PROJECT_ROOT}/three_uav_experiment.py"
