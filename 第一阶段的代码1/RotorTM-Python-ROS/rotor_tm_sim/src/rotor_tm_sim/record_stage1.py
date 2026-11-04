#!/usr/bin/env python3
"""Record real published ROS messages; never generate synthetic states."""
import sys,subprocess,signal,json,time
from pathlib import Path
import rospy
import roslib.packages
from recording_lifecycle import GracefulStop
sys.path.insert(0,'/mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码')
from data_paths import new_run_directory
rospy.init_node('stage1_data_recorder')
base=Path(rospy.get_param('~data_root'))
out=new_run_directory(base,rospy.get_param('~experiment_name','场景运行'))
metadata={'实验名称':rospy.get_param('~experiment_name','场景运行'),'实验编号':out.name,'数据性质':'ROS数值仿真原始消息，不是实测','状态':'记录中','开始墙钟时间戳':time.time(),'ROS主节点':str(__import__('os').environ.get('ROS_MASTER_URI'))}
metadata['仿真配置']=rospy.get_param('/sim',{})
metadata['控制参数匹配']=rospy.get_param('/control',{})
metadata['拉力反馈']=rospy.get_param('/tension_feedback',{})
from rotor_tm_utils.experiment_evidence import save_evidence
evidence_deadline=time.monotonic()+20
while not rospy.has_param('/sim/startup_evidence') and not rospy.is_shutdown() and time.monotonic()<evidence_deadline:
    time.sleep(.1)
save_evidence(out,rospy.get_param('/sim/startup_evidence',{}),
              {key:rospy.get_param(key,{}) for key in ['/experiment','/sim','/control','/actuator','/sensors','/tension_feedback']})
for key in ['payload_params_path','mechanism_params_path','rope_params_path','payload_control_gain_path']:
    value=metadata['仿真配置'].get(key)
    if value and Path(value).is_file():(out/(key+'.yaml')).write_bytes(Path(value).read_bytes())
def save():
    (out/'运行信息.json').write_text(json.dumps(metadata,ensure_ascii=False,indent=2),encoding='utf-8')
save()
(out/'数据说明.md').write_text("""# 场景原始运行数据
每次启动场景单独编号；同一场景内多次起飞/圆周服务请求仍在同一包中。
- 原始消息.bag：ROS原生消息，包含各话题自身时间戳。用 rosbag info 查看、rosbag play 回放。
- /payload/odom：载荷位置（米）、速度（米/秒）、四元数和角速度（弧度/秒）。
- /payload/des_traj：参考位置、速度和加速度；不是实际运动结果。
- /dragonfly*/odom：各无人机状态，单位同上。
- /dragonfly*/cable_force：绳索作用力（牛）等消息。
- /rope/endpoint_tensions：绳端拉力（牛）；/rope/max_strain：应变（无量纲）；/rope/slack_segments：松弛段数。
- /system/applied_thrust：实际施加的各机推力（牛）；/system/support_forces：理想地面支撑力（牛）。
- /simulation/phase：运行阶段；/controller_*/.../fm_cmd：控制推力（牛）和力矩（牛·米）；/payload/ext_wrench：外力与外力矩。
- /rosout_agg：ROS日志。未发布的话题不会凭空产生数据；不同话题异步采样，不等于对齐的表格。
- 运行信息.json：中文实验标记及参数快照；不是实验成功判定。
启动订阅有短暂延迟，包不保证包含进程启动前的数据。正常Ctrl+C退出后生成完整.bag；强制结束可能残留.bag.active，需要修复后才能读取。
模型和传感器简化限制见代码README。原始包不自动计算跟踪误差；圆周任务程序另存CSV和摘要。
""",encoding='utf-8')
regex=r'^(/payload/(odom|odom_ground_truth|des_traj|ext_wrench)|/dragonfly[0-9]+/(odom|odom_ground_truth|cable_force)|/rope/.*|/system/(applied_thrust|support_forces|true_cable_forces|applied_moments|rotor_forces|commanded_wrench)|/simulation/phase|/controller_[0-9]+/(.*fm_cmd|height_bias|tension_feedback|replay_snapshot)|/rosout_agg)$'
record_binary=roslib.packages.find_node('rosbag','record')[0]
p=subprocess.Popen([record_binary,'--lz4','-O',str(out/'原始消息.bag'),'--regex',regex],start_new_session=True)
stop=GracefulStop(p)
rospy.on_shutdown(stop)
rospy.loginfo('Data output: %s',str(out))
try:
    while not rospy.is_shutdown() and p.poll() is None:time.sleep(.1)
finally:
    stop()
    try:code=p.wait(timeout=20)
    except subprocess.TimeoutExpired:code=None
    metadata.update({'状态':'已关闭' if code==0 else '需检查记录器退出状态','记录器退出码':code,'结束墙钟时间戳':time.time()});save()
    if code==0:
        try:
            from audit_recorded_actuators import audit
            audit(out)
        except Exception as exc:
            (out/'执行器核查未完成.txt').write_text('原始包已保存；执行器核查未完成：'+repr(exc),encoding='utf-8')
