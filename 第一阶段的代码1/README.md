# 第一阶段代码1：保留的旧版圆周运输

本目录仅保留带地面起飞、两圈圆周运输、返回出发点的旧版运行链，不包含当前高速直线曲线改进版。

## 运行

1. 双击 启动RotorTM.cmd，等待地面场景与RViz。
2. 双击 开始圆周运输.cmd。任务脚本发现仍在地面时会申请起飞，悬停稳定后运行两圈并返回。
3. 起飞.cmd是可选的单独起飞入口，不必重复点击。
4. 结束时在场景终端Ctrl+C；再运行可重新开始。不要同时启动两套仿真，以免影响性能。

## 文件

- start-rotortm.sh、rotortm-env.sh、show-rviz.sh：场景、环境和显示恢复。
- circle-rotortm.sh、three_uav_experiment.py、circle_mission.py：起飞申请、圆周计时、返回与记录。
- takeoff-rotortm.sh：独立起飞入口。
- data_paths.py、experiment_plots.py、stage1_process_evaluation.py：编号、中文数据与图像、过程评价。
- 参数设置/已验证圆周配置：从旧运行参数冻结，18个参数/launch文件原始摘要与2026-10-31第0007次成功记录一致；仅将路径改至此目录。
- RotorTM-Python-ROS：旧版配套源代码与模型资源。它包含历史改进的起飞和绳索模型，不能称为完全未修改的官方原版。

本机运行仍依赖已经安装的WSL环境/root/rotortm_ws。此处冻结参数与代码2独立，不读取代码2的当前参数。原始数据继续写入项目 数据/圆周运输；没有删除历史数据。

整理不代表重新证明物理模型或全部性能。历史参数来源见 参数设置/圆周参数来源.json；整理后的验证另见 整理验证.md。
