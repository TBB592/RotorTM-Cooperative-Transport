# 当前开发版本：代码2

先阅读[项目交接](../交接/项目交接.md)，了解当前默认、结果边界和依赖。

1. 配置入口：`参数设置/当前控制实验.json`，当前spread_integral、山地圆柱、重载张开队形。
2. Windows本机双击`启动RotorTM.cmd`，仅启动并悬停；点击`开始运输.cmd`后开始。停止用原终端Ctrl+C，重跑先退出旧场景。启动脚本固定依赖WSL/ROS路径，新电脑需先准备环境。
3. 离线入口`synchronous_transport.py`，交互入口`synchronous_scene.py`；模块按`src/control`、`src/physics`、`src/planning`、`src/core`、`src/analysis`分类。
4. `tools/experiments`为批量实验与验收，`tests`为回归测试，`参数设置/阶段验证`为参数变化与稳定保持配置。
5. `开源基线`为冻结上游源码，保留许可；不得擅改。积分与绳索状态由原生模型推进，项目外围适配见交接。

默认不是PX4；NMPC存在于候选中，不代表默认或已经全面优于基线。历史8字入口名称不能代替当前任务配置。
