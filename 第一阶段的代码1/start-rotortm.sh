#!/bin/bash
set -e
source "/mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码1/rotortm-env.sh"
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec 9>/tmp/rotortm-scene-11321.lock
if ! flock -n 9; then
  echo "仿真已在运行，正在检查并恢复三维窗口，不重启当前任务。"
  exec 9>&-
  exec bash "$script_dir/show-rviz.sh"
fi
if timeout 4s python -c 'import rosnode,sys; sys.exit(0 if rosnode.rosnode_ping(sys.argv[1],max_count=1,verbose=False) else 1)' /sim >/dev/null 2>&1; then
  echo "检测到已有仿真，正在检查并恢复三维窗口。"
  exec 9>&-
  exec bash "$script_dir/show-rviz.sh"
fi
exec roslaunch -p 11321 "$script_dir/参数设置/已验证圆周配置/scene.launch"
