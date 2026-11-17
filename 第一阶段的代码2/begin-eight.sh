#!/bin/bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /root/rotortm_upstream_7c70274c/devel/setup.bash
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export ROS_MASTER_URI=http://localhost:11432
export ROS_HOSTNAME=localhost
exec /root/rotortm-venv/bin/python "$script_dir/src/planning/transport_trigger.py"
