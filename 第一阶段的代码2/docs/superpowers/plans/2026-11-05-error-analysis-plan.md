# 误差分析 Implementation Plan

**Goal:** 把已确认设计落实为可运行分析、候选控制器、真实对照数据及详细报告。

**Architecture:** 外部分析与外部控制候选；固定RotorTM EOM不改。原始数据不可覆盖。

**Tech Stack:** Python/numpy/scipy/matplotlib、WSL ROS Noetic、中文Markdown/PDF。

- [x] Task1：tests/test_error_analysis.py，先验证恒偏差分解、不等间隔时间加权、四元数双覆盖和非法时间输入；运行确认缺实现失败。
- [x] Task2：tests/test_composite_integral.py，验证复合误差输入、限幅/冻结/reset及约化定偏差响应；确认失败后实现control_candidates.py中的独立候选。
- [x] Task3：error_analysis.py读记录并输出中文JSON、误差序列和诊断图；保持原CSV哈希不变；用手算测试验证。
- [x] Task4：synchronous_transport.py与synchronous_scene.py新增候选和控制诊断记录；完整保存名义/真实参数、增益与源码哈希；upstream_analysis.py接入分析，不改旧RMSE含义。
- [x] Task5：run_error_study.py执行预先规定矩阵，输出索引、失败和配对比较；理想/质量工况、6组独立种子、步长检查；不从大量参数调优后仅展示最好一组。
- [x] Task6：参考文献保存公开全文/来源，报告写公式推导、字段来源、误差解释、实验结果与局限，PDF渲染检查。
- [x] Task7：已有测试通过、物理源码与原始记录哈希不变、入口仍先悬停后开始；按证据决定默认，更新README和交接说明。本次用户未要求再次上传GitHub。

测试命令：在代码2运行 python -m unittest discover -s tests -v；WSL中补跑依赖rospy的测试。对照通过执行run_error_study.py，在WSL现有Python中调用。
