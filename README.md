# 空中合力：多无人机协同吊运研究

借用RotorTM的模型、基础控制与可视化接口，研究三架无人机共同运输刚性载荷。当前版本建立了耦合力学、基础协同飞控、地面起飞、两圈返回和可复核的数据流程，尚未完成整个研究项目。

![最新圆周运输曲线](examples/two_turn_return/01_运输轨迹.png)

## 当前完成情况

- 刚体无人机、刚性载荷和单边弹性阻尼绳索的动力学积分；当前每根绳索一个连接单元，绳索质量按端点等效。
- 载荷位置姿态反馈、伪逆受力分配、绳索方向反馈、无人机几何姿态控制，以及有界四旋翼推力分配。
- 简化地面起飞、软收紧、抬升、队形调整、两圈圆周运输及返回出发悬停位置；不含自动降落。
- 独立真实对象与控制器标称参数配置、理想仿真拉力反馈、限幅高度积分补偿。
- 场景原始消息包、中文CSV、启动参数与初态快照、源码摘要、全程评价及每次自动生成的6张中文图片。
- 原始包正常关闭后核查实际总推力和单旋翼推力边界。

2026年10月25日保存的实验包括14组基础分项、8组反馈与刚度对照、一次完整ROS起飞与两圈返回及启动关闭自检。14组按各自脚本门槛通过，不代表所有条件下安全；姿态脉冲实验允许水平漂移。8组对照没有证明拉力反馈显著改善位置跟踪。已有83项软件检查和新增证据检查与运输实验分别统计。

第一阶段主体已建立，仍需整理完整的力/绳长步长对照、姿态角速度曲线和最终复现验收。完整约束分配主要属于第二阶段；噪声、时延和参数失配研究主要属于第三阶段，不作为第一阶段尚未完成的算法要求。

## 依赖与构建

使用Ubuntu 20.04 / ROS Noetic和兼容的Python环境，需NumPy、SciPy、PyYAML、Matplotlib及各包的ROS依赖。代码不是独立安装软件，也没有自带WSL、Ubuntu、ROS或Python安装包。

在已有环境中，将整个仓库放入catkin工作空间的src后构建，例如：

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

同一工作空间内不能放两个同名RotorTM包。构建时使用与ROS兼容的解释器。上述命令不负责安装ROS或Python依赖。

## 运行

在仓库根目录依次使用不同终端：

```bash
# 启动场景
bash start-rotortm.sh

# 开始任务：必要时先起飞，然后执行两圈并返回悬停
bash circle-rotortm.sh
```

只想执行起飞可使用 `bash takeoff-rotortm.sh`。Windows入口为同目录的 `启动RotorTM.cmd`、`起飞.cmd`、`开始圆形运动.cmd`，需要已安装对应WSL环境；`run-wsl.ps1`允许指定发行版和Linux用户。

`rotortm-env.sh`自动定位本仓库。可用 `ROTORTM_WS`、`ROTORTM_VENV` 指定工作空间及可选虚拟环境，用 `ROTORTM_DATA_ROOT` 指定数据目录；默认写入本仓库的 `data/`。圆周任务会在该次结果目录生成图片。中文绘图优先使用Windows微软雅黑或Linux的Noto CJK字体；缺少字体会写明绘图失败，原始数据不受影响。

关闭场景时在启动终端按Ctrl+C并等待原始消息包正常封包。只关闭RViz不等于停止后台仿真；再次点击启动可能只是恢复窗口。新代码需重启相关进程才会加载。

## 检查与分项实验

完成构建并加载环境后：

```bash
source ./rotortm-env.sh
python -m unittest discover -s RotorTM-Python-ROS/tests -v
python -m unittest test_stage1_evidence test_experiment_plots -v

# 目录必须使用新的名称，避免覆盖原始实验
python RotorTM-Python-ROS/experiments/stage1/run_proposal_phase1.py "$ROTORTM_DATA_ROOT/基础分项_新批次"
python RotorTM-Python-ROS/experiments/stage1/compare_feedback_and_elasticity.py "$ROTORTM_DATA_ROOT/反馈对照_新批次"
```

基础实验的JSON、CSV会保存到指定目录；六张自动图片针对圆周任务，其他分项图片需要相应分析步骤。历史审计脚本在 `experiments/stage1/`，各自条件和输出口径以源码说明为准，不与当前运输实验混算成功率。

## 仓库内容和边界

- `RotorTM-Python-ROS/`：动力学、控制、配置、消息、模型资源、测试及实验脚本。
- 根目录任务、绘图、记录评价脚本和跨平台入口。
- [两圈示例](examples/two_turn_return/)：新版本实际产生的6张图片、摘要、过程评价与执行器核查。
- [第一阶段汇总](examples/stage1/)：基础分项、步长与公平对照量化结果。
- [本轮验证说明](docs/第一阶段验证说明.md)：证据范围与未解决问题。
- [实现原理PDF](docs/第一阶段实现方法与数学原理报告.pdf)及同名LaTeX源码：2026年10月24日的方法说明，数据案例与10月25日验证分开阅读。

完整CSV、ROS消息包、机器路径快照、缓存、编译产物、旧版临时调试脚本和论文安装资料不随仓库上传。本机原始实验数据仍保留；仓库示例不足以独立重算每个实验，复核时应运行脚本生成自己的原始证据。

弹性材料、旋翼偏航系数及地面接触尚未实物标定。单连接绳索不解析真实松绳形状；无完整碰撞、断裂、电机滞后或安全保证。参数和任务参考可以预设，实际运动、受力与结论必须来自积分和记录。

## 来源与许可

基于Guanrui Li、Xinyang Liu、Giuseppe Loianno的RotorTM。保留 [上游说明](RotorTM-Python-ROS/README.md)、[许可证](LICENSE)和[修改说明](NOTICE.md)。原模型、基础控制及资源不作为本项目原创。原论文链接见上游说明；本仓库按随附GNU GPL v3或更新版本条款分发。
