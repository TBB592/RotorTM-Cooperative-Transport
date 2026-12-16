#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/noetic/setup.bash
source /root/rotortm_upstream_7c70274c/devel/setup.bash
source /root/rotortm-venv/bin/activate
uname -r | grep -i wsl2
test "$(rosversion -d)" = noetic
for package in rotor_tm rotor_tm_control rotor_tm_msgs rotor_tm_utils rviz; do
    rospack find "$package"
done
python -B - <<'PY'
import sys, rospy, rosbag, scipy, cvxopt, rotor_tm_msgs, synchronous_scene
from mountain_profile import independent_parameters
from pathlib import Path
import json
cfg=json.loads(Path("参数设置/山地统一实验.json").read_text(encoding="utf8"))
p,u=independent_parameters(Path("参数设置")/cfg["重载基准"])
assert "mujoco" not in sys.modules
print("ROS Noetic, Python",sys.version.split()[0],"aircraft",len(u),"payload",p.mass,"kg")
PY
bash -n ./start-transport.sh
