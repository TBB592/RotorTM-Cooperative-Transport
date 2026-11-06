# Coupled NMPC Implementation Plan

**Goal:** 接入并实际验证载荷—绳索耦合NMPC候选，保留原对象和基线。
**Architecture:** 独立预测模型、非线性优化器、原版姿态接口和数据分析模块。按已批准设计在当前会话逐项执行。
**Tech Stack:** Python3.8、CasADi3.6.7/IPOPT、原RotorTM、NumPy/Matplotlib。

- [x] tests/test_coupled_nmpc.py：先验证悬停、约束与随机耦合状态导数，再解悬停及横向跟踪问题；缺模块时失败。
- [x] coupled_prediction.py：符号状态/输入、耦合质量矩阵、拉力、定长运动学、RK4与参数转换；与原版导数数值核查。
- [x] coupled_nmpc.py：有界输入、正张力、倾角和中心距离约束，多重射击、热启动、独立可行性复核与异常记录。
- [x] nmpc_policy.py：命令解码成原版quadrotor_attitude_controller的期望姿态；测量/估计通道与对象保持分离。
- [x] synchronous_transport.py、synchronous_scene.py：新增coupled_nmpc选项；NMPC实际求解日志、预测状态参考及配置快照，保持手动开始。
- [x] nmpc_report.py及误差输出链：中文曲线和含义、求解耗时、预测/执行偏差；不篡改原始CSV。
- [x] 单圈理想先验与真实运行，通过后质量误差与噪声时延对照；失败保留。依实际结果决定默认。
- [x] 回归、受保护500文件哈希、实现报告与交接更新；本轮不上传GitHub。

验证命令（WSL环境source现有ROS）：`/root/rotortm-venv/bin/python -m unittest discover -s tests -p test_coupled_nmpc.py -v`；实际实验由新增验证脚本使用run()生成新编号目录，逐机数据和图仍来自真实积分。

实施/验证已执行，不代表全部工况通过：理想改善，质量失配有静差，噪声时延失败，未达到实时；默认不替换。最终采用5Hz轨迹规划＋100Hz跟踪/姿态及精确曲率；早期10Hz/曲率近似结果保留。
