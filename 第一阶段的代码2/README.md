# 当前开发版本：代码2

**2026-12-17**　[与队友 E11 对照及 140 次空中补核](../报告/山地队形配对_20261215/双线对照/README.md) · [参数扰动与停机回查](../报告/山地队形配对_20261215/参数扰动/README.md) · [连续联合 30 次](../报告/山地队形配对_20261215/联合验证/README.md) · [分段对照及 6707 失败回放](../报告/山地队形配对_20261215/起吊分段/README.md) · [分段联合 30 次](../报告/山地队形配对_20261215/分段联合验证/README.md)

**2026-12-15 山地联合验收。** [起吊交接失稳](../报告/山地交接复验_20261215/README.md)已定位到交接控制律和执行器响应不匹配。固定队形在[固定风场 30 个种子](../报告/山地独立验证_20261215/README.md)上全部通过。[变风场 30 组对照](../报告/山地队形配对_20261215/README.md)中两侧均通过，预览队形将运输位置 RMSE 均值从 30.28 降至 3.25 厘米。原双击入口保留历史基线。

### 复现 MuJoCo 联合工况

保留完整仓库目录结构，进入本目录，用 Python 3.13 环境运行。全量回归测试会读取仓库根目录下的参考文献机型文件。脚本默认只做离线计算，不需要 ROS。显示中文对照图需要微软雅黑或 Noto Sans CJK 等字体。

```sh
python -m pip install -r requirements-mountain.txt
python tools/experiments/large_mountain_ground_cycle.py --takeoff-controller formation_matched --seed 6100
python tools/experiments/large_mountain_ground_cycle.py --takeoff-controller preview_matched --seed 6100
```

上面两次仿真依次使用固定和预览队形，采用 40 毫秒通信时延和 50 毫秒执行器时间常数。

**复现更严格的联合扰动**时，运行下列命令。位置与速度时延、实际执行器时间常数均为 60 毫秒，叠加阵风、质量与惯量偏差、单绳长度差、测力偏差和惯性测量噪声。七次平滑减推只在三机持续触地后生效，时长仍为 1.5 秒。

```sh
python tools/experiments/large_mountain_ground_cycle.py --condition noise_delay_actuator --takeoff-controller preview_matched --stress combined --shutdown-profile septic --seed 6600
```

Windows 可双击 [复验山地联合工况.cmd](复验山地联合工况.cmd) 运行这一组并回放。脚本优先使用当前激活的虚拟环境，再尝试代码2下的 `.venv`，最后使用系统的 `python`。本次在 Linux 核对了脚本参数和离线仿真，未在 Windows 实机打开窗口。也可以直接查看[种子 6600 的完整回放和起吊子步复核](../报告/山地队形配对_20261215/联合验证/种子6600/README.md)。

需要回放时可在单次实验命令末尾追加 `--view`。省略控制器参数时保留原 `baseline`，默认种子会触发保护。每次运行打印结果目录，返回码 0 表示验收通过，2 可能表示未通过或命令参数有误，需查阅输出。详细分组见[验证方案](../报告/山地队形配对_20261215/试验计划.md)。

### 原有入口与模型边界

先阅读[项目交接](../交接/项目交接.md)，了解当前默认、结果边界和依赖。

1. 配置入口：`参数设置/当前控制实验.json`，当前spread_integral、山地圆柱、重载张开队形。
2. Windows本机双击`启动RotorTM.cmd`，仅启动并悬停；点击`开始运输.cmd`后开始。停止用原终端Ctrl+C，重跑先退出旧场景。启动脚本固定依赖WSL/ROS路径，新电脑需先准备环境。
3. 离线入口`synchronous_transport.py`，交互入口`synchronous_scene.py`；模块按`src/control`、`src/physics`、`src/planning`、`src/core`、`src/analysis`分类。
4. `tools/experiments`为批量实验与验收，`tests`为回归测试，`参数设置/阶段验证`为参数变化与稳定保持配置。
5. `开源基线`为冻结上游源码，保留许可；不得擅改。积分与绳索状态由原生模型推进，项目外围适配见交接。

当前山地任务采用三柱已知地图和人工势场山脚绕行，设置参考航迹穿越 20 m 的风廊。双击 `运行并回放.cmd` 可先算后播，`回放山地记录.cmd` 可重播。 [整程验收与使用说明](../报告/山地调整_20261122/本轮山地实施与验收.md)

大机从离地到山顶触地的全过程统一双击 `运行山地起降全程.cmd`。它在同一次 MuJoCo 运行中计算起飞、人工势场绕障、约 20 米风廊、箱体交付和三机落地，同时启用测量噪声、通信时延及执行器滞后与限幅。有有效帧时自动回放实际运动。误差参数从 `参数设置/大机全程非理想参数.json` 读取。

每次只在 `数据/05_其他实验/大机山地起降/第XXXX次_日期` 保存一份结果，采样、曲线、输入和停机原因在同一目录。原基线联合工况在起飞阶段触发保护，查看[实施记录](../报告/大机全程非理想_20261122/实施与验证.md)。

起飞诊断候选可用 `python tools/experiments/large_mountain_ground_cycle.py --takeoff-controller actuator_matched` 复验。三个种子均完成起吊并转入运输，随后触发实际倾角保护。运行失败会在同一数据目录额外保存 `停机瞬间.json`。详见[起飞根因与候选复验](../examples/20261127_山地起降接力证据/起飞匹配复验/README.md)。

默认不是PX4；NMPC存在于候选中，不代表默认或已经全面优于基线。历史8字入口名称不能代替当前任务配置。
