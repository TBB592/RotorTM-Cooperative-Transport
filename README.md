# 空中合力 · RotorTM Cooperative Transport

基于 RotorTM 的多无人机协同吊运研究仿真代码。当前主场景为三架无人机通过绳索共同运输刚性载荷，支持地面起飞、理想拉力反馈、完整两圈圆周运输、返回出发点上方悬停，以及中文编号实验数据记录。

本仓库包含源码、配置、运行所需三维模型、测试和一组示例摘要。**不包含 Ubuntu/WSL、ROS、Python 环境安装包、论文PDF、完整实验数据或历史备份。**

![Two-turn simulation example](examples/two_turn_return/two_turn_return.png)

## 项目来源

基于 Guanrui Li、Xinyang Liu、Giuseppe Loianno 的 **RotorTM: A Flexible Simulator for Aerial Transportation and Manipulation**。原项目说明保留在 [RotorTM-Python-ROS/README.md](RotorTM-Python-ROS/README.md)，许可原文见 [LICENSE](LICENSE)，本地修改见 [NOTICE.md](NOTICE.md)。原有模型、控制框架和资源不作为本项目原创。

论文：[arXiv 2205.05140](https://arxiv.org/abs/2205.05140)，DOI `10.1109/TRO.2023.3336320`。代码依据原项目 GNU GPL v3 或更新版本许可发布。

## 已实现内容

- 三机刚性载荷协同运输及单向弹性阻尼绳索，默认每根绳索一个连接单元。
- 简化地面起步：自由上升、软收绳、提升载荷、队形调整和实际状态稳定交接。
- 理想模拟拉力反馈，以及端点等效质量/惯量的控制参数匹配。
- 圆周加减速导数修正，默认完整两圈后返回起飞后悬停位置，不自动降落。
- RViz查看器恢复：后台仿真未退出时重新打开窗口，避免重复启动仿真。
- 场景原始ROS消息录制、中文编号目录、中文表头圆周CSV及指标摘要。
- 力学一致性、积分步长、轨迹导数、零推力、限推力、质量失配及外力核查脚本。

## 代码布局

```text
.
├── README.md / NOTICE.md / LICENSE
├── rotortm-env.sh                  环境与本次检出路径
├── start-rotortm.sh / show-rviz.sh  启动及查看器恢复
├── takeoff-rotortm.sh              起飞服务入口
├── circle-rotortm.sh               两圈任务入口
├── three_uav_experiment.py         执行、记录及评价圆周任务
├── circle_mission.py / data_paths.py
├── run-wsl.ps1 / *.cmd             Windows到WSL的包装入口
├── RotorTM-Python-ROS/
│   ├── rotor_tm_sim/               动力学、起飞、录制与RViz资源
│   ├── rotor_tm_control/           协同控制、理想拉力反馈和参数匹配
│   ├── rotor_tm_config/            机型、载荷、吊点和绳索参数
│   ├── rotor_tm_traj/              参考轨迹及ROS服务
│   ├── rotor_tm_msgs/              消息定义
│   ├── rotor_tm_utils/             参数和姿态数学工具
│   ├── rotor_tm_keyboard2wrench/   手动外力工具
│   ├── experiments/stage1/         第一阶段任务和数值核查
│   └── tests/                     自动检查
└── examples/two_turn_return/       一次仿真摘要与曲线
```

## 环境与工作空间

已运行验证的原环境为 Ubuntu 20.04 / ROS Noetic / Python 3.8，Windows通过WSL图形环境显示RViz。新机器需要自行配置这些依赖；本仓库不是软件安装包。算法用到 NumPy、SciPy、PyYAML、CVXOPT，完整ROS依赖见各包的 `package.xml` 和原项目说明。

建议把**本仓库直接放进 catkin 工作空间的src下并构建**，使ROS实际运行源码就是本次检出内容，避免维护两份副本。若机器已经有另一份RotorTM，先处理重复ROS包名；不要将两个副本同时放进同一个工作空间。

示例目录（在已经安装ROS及Python依赖后）：

```bash
mkdir -p ~/rotortm_ws/src
cd ~/rotortm_ws/src
git clone https://github.com/TBB592/RotorTM-Cooperative-Transport.git
source /opt/ros/noetic/setup.bash
cd ~/rotortm_ws
catkin_make
cd src/RotorTM-Cooperative-Transport
find RotorTM-Python-ROS -name '*.py' -exec chmod +x {} +
```

`rotortm-env.sh` 默认工作空间为 `$HOME/rotortm_ws`，可选虚拟环境为 `$HOME/rotortm-venv`。可通过 `ROTORTM_WS`、`ROTORTM_VENV` 指定自己的位置。检出路径自动解析；无需使用作者电脑的Windows用户名或桌面路径。构建与Python环境必须使用兼容的解释器及已安装依赖；上述命令不负责安装ROS本身。

## 运行

在Linux/WSL中打开三个终端，各自在仓库根目录操作：

```bash
# 终端1：启动场景，保持运行
bash start-rotortm.sh
```

```bash
# 终端2：地面起飞到约1米高度并悬停
bash takeoff-rotortm.sh
```

```bash
# 终端3：完整两圈后返回出发点上方悬停
bash circle-rotortm.sh
```

圆周入口也能在地面状态先触发起飞。默认半径1米、匀速周期10秒，加速8秒、匀速12秒、减速8秒，参考运动共28仿真秒，另记录5秒悬停。仿真时间不等于电脑实际等待时间。

在已安装对应WSL环境的Windows上，也可使用三个中文 `.cmd` 入口。默认发行版 `Ubuntu-20.04`、Linux用户 `root`；其他配置可直接调用 `run-wsl.ps1 -Distro ... -LinuxUser ... -Action start`。这些包装不会安装依赖。

关闭RViz仅关闭查看器。需要重看窗口可再次运行启动入口；需要从地面重新开始，应在原场景终端按Ctrl+C，等待记录和节点正常退出，再重新启动。

手动调用闭合两圈服务：先 `source ./rotortm-env.sh`，确认已经稳定悬停，再执行：

```bash
rosservice call /traj_generator/Circle "{radius: 1.0, T: 10.0, duration: 12.0}"
```

`duration`只表示匀速段。手动服务从调用时当前位置出发，不执行圆周任务程序的CSV和统计导出，但主场景仍可录制原始消息。

## 数据记录

默认数据位于本次检出的 `data/`，通过 `.gitignore` 排除：

- `原始运行/场景运行/第0001次_年月日时分秒/`：ROS消息包、中文运行信息与话题说明；同一场景可包含多次任务。
- `圆周运输/第0001次_年月日时分秒/`：`trajectory.csv`、`中文采样数据.csv`、原始及中文摘要、字段说明。
- `起飞核查/第0001次_.../`：一批离线核查；单项运行另存 `起飞单项核查/`。

每类任务分别编号，目录时间采用北京时间。CSV两种表头版本包含相同的原始数值。正常Ctrl+C关闭场景后，`.bag.active`完成为`.bag`；强制结束可能需要修复未完成文件。

`ROTORTM_OUTPUT_DIR` 可指定圆周输出目录；设置后不会再额外创建编号层。`ROTORTM_DATA_ROOT` 控制任务脚本数据根目录，手动roslaunch若需同一自定义根目录，还应传入 `data_root:=<目录>/原始运行`。

## 检查与复现

先在仓库根目录加载环境，再进入源码目录：

```bash
source ./rotortm-env.sh
cd RotorTM-Python-ROS
PYTHONDONTWRITEBYTECODE=1 python -m unittest discover -s tests -q
python experiments/stage1/run_takeoff_audits.py
python experiments/stage1/audit_independent_physics.py
```

`run_takeoff_audits.py`生成标称、旧方案、零推力、限推力、质量失配、外力脉冲、减半积分子步等工况。独立力学核查优先读取最近一批。仿真失败保留为失败，不将None改为成功。

有窗口的完整核查：在没有已有主场景的条件下，从仓库根目录执行：

```bash
bash RotorTM-Python-ROS/experiments/stage1/run_live_audit.sh
```

完整消息包和批量数据不随仓库上传。示例仅代表一次数值运行，不能据此证明广泛鲁棒性。

## 已知限制

当前绳索参数为示例，尚未实物标定。单元模型不能求解松绳的真实形状、绳地摩擦、甩绳或绳间接触；松绳虚线仅表示连接关系。地面是简化平面支撑，不含完整起落架接触与倾覆。位置、速度和拉力是理想仿真读数，不是实测传感器数据。

当前起飞控制、空中控制和数值检查支持基础仿真研究；尚未完成真实绳索、真实传感器及实机运输验证。不宣称复现论文全部实验，也不宣称真实运输安全已获得保证。
