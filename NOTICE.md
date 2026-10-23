# 来源与本地修改说明

本项目基于 RotorTM: A Flexible Simulator for Aerial Transportation and Manipulation，作者 Guanrui Li、Xinyang Liu、Giuseppe Loianno。上游论文 DOI: 10.1109/TRO.2023.3336320；arXiv: https://arxiv.org/abs/2205.05140。

原项目README与许可证保留于 RotorTM-Python-ROS/。代码按随附GNU GPL v3或更新版本条款发布，不将上游代码主张为本项目原创。

本地修改（2026年10月）：单向弹性阻尼绳索与端点等效质量；简化地面起飞；理想拉力反馈与控制参数匹配；圆周减速导数修正；闭合两圈参考；查看器恢复；中文编号实验数据、ROS原始消息记录与数值审计。GitHub上传版本另外整理了路径与启动包装，不改变动力学方程。

本项目为研究仿真，不宣称真实绳索、真实接触或实机运输已验证。
