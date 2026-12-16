#!/bin/bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /root/rotortm_upstream_7c70274c/devel/setup.bash
set -u
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [ "${1:-current}" = current ]; then
  options=()
  if [ "${3:-visual}" = headless ]; then options=(--headless); fi
  if [ "${3:-visual}" = replay ]; then options=(--headless --replay); fi
  if [ "${4:-default}" = nmpc ]; then options+=(--nmpc); fi
  case "${4:-default}" in
    preview) options+=(--wind-preview) ;;
    calm) options+=(--air-calm) ;;
    strong) options+=(--air-strong) ;;
  esac
  exec /root/rotortm-venv/bin/python "$script_dir/synchronous_scene.py" "${options[@]}"
fi
prefix="速度"
if [ "${2:-fixed}" = scaled ]; then prefix="达速"; fi
if [ "${1:-current}" = current ]; then
  mission="$script_dir/参数设置/运输任务/当前运输任务.json"
else
  mission="$script_dir/参数设置/运输任务/${prefix}${1}米每秒.json"
fi
if [ ! -f "$mission" ]; then echo "无对应任务配置：$mission"; exit 1; fi
options=(--visual --keep-open --wait-for-start)
if [ "${3:-visual}" = headless ]; then options=(); fi
exec /root/rotortm-venv/bin/python "$script_dir/run_literature_baseline.py" --profile "$script_dir/参数设置/论文参考三机科研平台_代理参数/profile.json" --mission "$mission" --port 11432 "${options[@]}"
