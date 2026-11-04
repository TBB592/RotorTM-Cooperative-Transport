#!/bin/bash
set -e
source "/mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码1/rotortm-env.sh"
# A separate lock serializes display recovery; do not inherit scene ownership.
exec 8>/tmp/rotortm-rviz-11321.lock
if ! flock -n 8; then
  echo "三维窗口已经在打开或由另一个恢复入口管理，请查看任务栏。"
  exit 0
fi
if timeout 4s python -c 'import rosnode,sys; sys.exit(0 if rosnode.rosnode_ping(sys.argv[1],max_count=1,verbose=False) else 1)' /rviz >/dev/null 2>&1; then
  echo "RViz 已在运行，请查看任务栏或使用 Alt+Tab 切换窗口。"
  exit 0
fi
export DISPLAY="${DISPLAY:-:0}"
export QT_QPA_PLATFORM=xcb
export LIBGL_ALWAYS_SOFTWARE=1
echo "正在重新打开 RViz。关闭本窗口只停止本次查看器，原仿真继续运行。"
exec roslaunch -p 11321 rotor_tm rviz.launch
