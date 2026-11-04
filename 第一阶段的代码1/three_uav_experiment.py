#!/usr/bin/env python3
"""Run and record the official three-UAV circular transport example."""
import csv,json,math,time,fcntl,os
from data_paths import new_run_directory
from circle_mission import closed_circle_timing
from datetime import datetime,timezone,timedelta
from pathlib import Path
import rospy
import numpy as np
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
from rotor_tm_msgs.msg import PositionCommand
from rotor_tm_traj.srv import Line,Circle
from std_msgs.msg import Float64MultiArray

# Advisory lock is released automatically, including on Ctrl+C or an error.
lock_port=os.environ.get('ROS_MASTER_URI','default').replace('/','_').replace(':','_')
lock_file=open('/tmp/rotortm-circle-experiment-'+lock_port+'.lock','w')
try:
    fcntl.flock(lock_file,fcntl.LOCK_EX|fcntl.LOCK_NB)
except BlockingIOError:
    raise SystemExit('An experiment is already running. Wait for it to finish before starting another.')
rospy.init_node('three_uav_reproduction',anonymous=True)
mission=rospy.get_param('/experiment/mission',{})
radius=float(mission.get('radius_m',1.));period=float(mission.get('period_s',10.))
height=float(mission.get('height_m',1.));turns=int(mission.get('turns',2));hold=float(mission.get('hold_s',5.))
angular_acceleration=float(mission.get('angular_acceleration_rad_s2',math.pi/40))
# The external driver may start before roslaunch has uploaded its parameters.
rospy.wait_for_message('/payload/odom',Odometry,timeout=30)
flexible=rospy.get_param('/sim/rope_model','ideal')in ('flexible','hybrid')
state={'odom':None,'desired':None,'robots':{},'rope':{}}
def odom_callback(message): state['odom']=message
def desired_callback(message): state['desired']=message
def robot_callback(message,index): state['robots'][index]=message
subscribers=[rospy.Subscriber('/payload/odom',Odometry,odom_callback,queue_size=1),rospy.Subscriber('/payload/des_traj',PositionCommand,desired_callback,queue_size=1)]
for i in range(1,4): subscribers.append(rospy.Subscriber('/dragonfly%d/odom'%i,Odometry,robot_callback,callback_args=i,queue_size=1))
if flexible:
    for topic in ['endpoint_tensions','max_strain','slack_segments']:
        def update_rope(message,key=topic): state['rope'][key]=list(message.data)
        subscribers.append(rospy.Subscriber('/rope/'+topic,Float64MultiArray,update_rope,queue_size=1))
for name in ['/traj_generator/Line','/traj_generator/Circle']: rospy.wait_for_service(name,timeout=20)
deadline=time.monotonic()+10
while state['odom'] is None and time.monotonic()<deadline: rospy.sleep(.1)
if state['odom'] is None: raise RuntimeError('No payload odometry; start RotorTM first.')
if flexible and rospy.get_param('/sim/ground_start',False):
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    phase=rospy.wait_for_message('/simulation/phase',String,timeout=10).data
    if phase=='ground':
        response=rospy.ServiceProxy('/simulation/takeoff',Trigger)()
        if not response.success:raise RuntimeError(response.message)
    deadline_takeoff=time.monotonic()+240
    last_phase=None
    while phase!='airborne':
        if phase!=last_phase:print('Takeoff phase: '+phase,flush=True);last_phase=phase
        if phase=='takeoff_timeout_hold' or time.monotonic()>deadline_takeoff:raise RuntimeError('Ground takeoff did not complete; circle was not started')
        phase=rospy.wait_for_message('/simulation/phase',String,timeout=10).data
    print('Ground takeoff complete.',flush=True)
def request_trajectory(service,args,timeout=45):
    deadline_request=time.monotonic()+timeout
    while not rospy.is_shutdown():
        response=service(*args)
        if response.success:return response
        if time.monotonic()>deadline_request:raise RuntimeError(response.message)
        rospy.sleep(.2)
print('Preparing payload at configured transport height %.3f m...'%height,flush=True)
initial=state['odom'].pose.pose.position
departure_xy=np.array([initial.x,initial.y])
if abs(initial.z-height)>.02:
    request_trajectory(rospy.ServiceProxy('/traj_generator/Line',Line),([Point(initial.x,initial.y,height)],))
deadline=time.monotonic()+40
stable=0
while time.monotonic()<deadline and not rospy.is_shutdown():
    m=state['odom']; p=m.pose.pose.position; v=m.twist.twist.linear
    stable=stable+1 if abs(p.z-height)<.05 and np.linalg.norm(np.array([p.x,p.y])-departure_xy)<.05 and np.linalg.norm([v.x,v.y,v.z])<.1 else 0
    if stable>=10: break
    rospy.sleep(.1)
else: raise RuntimeError('Payload did not reach configured stable hover; experiment stopped.')
rospy.sleep(1)
timing=closed_circle_timing(period,turns=turns,angular_acceleration=angular_acceleration)
home=state['odom'].pose.pose.position
home_payload=np.array([home.x,home.y,home.z])
startup_evidence=rospy.get_param('/sim/startup_evidence',{})
task_ros_parameters={key:rospy.get_param(key,{}) for key in ['/experiment','/control','/actuator','/sensors','/tension_feedback','/sim/physical_parameters']}
task_start_state={'载荷位置_米':home_payload.tolist(),'说明':'圆周出发悬停状态；场景地面初态见启动冻结证据'}
home_uavs=np.array([[state['robots'][i].pose.pose.position.x,state['robots'][i].pose.pose.position.y,state['robots'][i].pose.pose.position.z] for i in range(1,4)])
print('Closed circle: turns=%d, radius=%.3f m, period=%.3f s, cruise=%.1f s, total=%.1f s.'%(turns,radius,period,timing['cruise_duration_s'],timing['total_duration_s']),flush=True)
request_trajectory(rospy.ServiceProxy('/traj_generator/Circle',Circle),(radius,period,timing['cruise_duration_s']))
circle_started_at=datetime.now(timezone(timedelta(hours=8))).isoformat()
t0=state['odom'].header.stamp.to_sec(); deadline=time.monotonic()+max(150,10*(timing['total_duration_s']+hold)); rows=[]; last_report=-1; rate=rospy.Rate(float(mission.get('sample_rate_hz',20.)))
while not rospy.is_shutdown() and state['odom'].header.stamp.to_sec()-t0<timing['total_duration_s']+hold:
    if time.monotonic()>deadline: raise RuntimeError('Simulation did not advance to experiment completion')
    actual=state['odom']; desired=state['desired']
    if desired is not None:
        p=actual.pose.pose.position; d=desired.position; q=actual.pose.pose.orientation
        tilt=math.degrees(math.acos(float(np.clip(1-2*(q.x*q.x+q.y*q.y),-1,1))))
        row=[state['odom'].header.stamp.to_sec()-t0,p.x,p.y,p.z,d.x,d.y,d.z,tilt]
        for i in range(1,4):
            if i not in state['robots']: raise RuntimeError('Missing UAV %d odometry'%i)
            u=state['robots'][i].pose.pose.position; row.extend([u.x,u.y,u.z])
        if flexible:
            if any(k not in state['rope'] for k in ['endpoint_tensions','max_strain','slack_segments']):
                raise RuntimeError('Flexible cable telemetry is missing')
            row+=state['rope']['endpoint_tensions']+state['rope']['max_strain']+state['rope']['slack_segments']
        for i in range(1,4):
            u=state['robots'][i];v=u.twist.twist.linear;q=u.pose.pose.orientation;w=u.twist.twist.angular
            row.extend([v.x,v.y,v.z,q.w,q.x,q.y,q.z,w.x,w.y,w.z,u.header.stamp.to_sec()-t0])
        row.append(actual.header.stamp.to_sec()-desired.header.stamp.to_sec())
        payload_velocity=actual.twist.twist.linear
        row.extend([payload_velocity.x,payload_velocity.y,payload_velocity.z])
        if not np.isfinite(row).all(): raise RuntimeError('Non-finite simulation state detected')
        rows.append(row)
    step=int((state['odom'].header.stamp.to_sec()-t0)//5)
    if step!=last_report: print('Transport elapsed %.1f s'%(state['odom'].header.stamp.to_sec()-t0),flush=True);last_report=step
    rate.sleep()
if len(rows)<10: raise RuntimeError('Insufficient experiment samples')
check=np.asarray(rows)
if np.ptp(check[:,4])<1.5*radius or np.ptp(check[:,5])<1.5*radius:
    raise RuntimeError('Circle request was not executed: desired trajectory did not traverse a circle')
output=Path(os.environ['ROTORTM_OUTPUT_DIR']) if os.environ.get('ROTORTM_OUTPUT_DIR') else new_run_directory(Path(__file__).resolve().parent.parent/'数据','圆周运输')
output.mkdir(parents=True,exist_ok=True)
headers=['t','x','y','z','x_des','y_des','z_des','tilt_deg']+['uav%d_%s'%(i,k) for i in range(1,4) for k in ['x','y','z']]
if flexible:
    headers += ['bottom_tension_%d_N'%i for i in range(1,4)]+['top_tension_%d_N'%i for i in range(1,4)]+['max_strain_%d'%i for i in range(1,4)]+['slack_segments_%d'%i for i in range(1,4)]
for i in range(1,4):headers += ['uav%d_%s'%(i,k) for k in ['vx','vy','vz','qw','qx','qy','qz','wx','wy','wz','time']]
headers += ['reference_age_s']
headers += ['payload_vx','payload_vy','payload_vz']
with (output/'trajectory.csv').open('w',newline='') as f:
    writer=csv.writer(f);writer.writerow(headers);writer.writerows(rows)
a=np.asarray(rows);err=np.linalg.norm(a[:,1:4]-a[:,4:7],axis=1)
summary={'scenario':'Local three-UAV circular transport; physical and nominal configurations recorded separately','radius_m':radius,'period_s':period,'turns':timing['turns'],'cruise_duration_s':timing['cruise_duration_s'],'ramp_duration_s':timing['ramp_duration_s'],'reference_total_duration_s':timing['total_duration_s'],'payload_height_m':height,'cable_lengths_m':rospy.get_param('/sim/physical_parameters',{}).get('cable_lengths_m',[]),'samples':len(rows),'position_rmse_m':float(np.sqrt(np.mean(err**2))),'max_position_error_m':float(err.max()),'max_tilt_deg':float(a[:,7].max()),'final_position_error_m':float(err[-1]),'actual_position_min_m':a[:,1:4].min(axis=0).tolist(),'actual_position_max_m':a[:,1:4].max(axis=0).tolist(),'scope':'Configured simulation experiment, not measured flight or original paper results.'}
summary['max_uav_tilt_deg']=[float(np.degrees(np.arccos(np.clip(1-2*(a[:,headers.index('uav%d_qx'%i)]**2+a[:,headers.index('uav%d_qy'%i)]**2),-1,1))).max()) for i in range(1,4)]
summary['max_uav_speed_m_s']=[float(np.linalg.norm(a[:,[headers.index('uav%d_%s'%(i,k)) for k in ['vx','vy','vz']]],axis=1).max()) for i in range(1,4)]
summary['max_reference_age_s']=float(a[:,headers.index('reference_age_s')].max())
summary['physical_parameter_snapshot']=rospy.get_param('/sim/physical_parameters',{})
summary['takeoff_nominal_parameter_snapshot']=rospy.get_param('/sim/takeoff_nominal_parameters',{})
summary['airborne_nominal_parameter_snapshots']={str(i):rospy.get_param('/controller_%d/nominal_parameters'%i,{}) for i in range(1,4)}
summary['controller_parameters_match_rope']=rospy.get_param('/control/match_rope_parameters',False)
summary['tension_feedback_enabled']=rospy.get_param('/tension_feedback/enabled',False)
if flexible:
    summary['scenario']='Three-UAV transport with endpoint-equivalent unilateral elastic-damped cables'
    summary['scope']='Example material parameters; endpoint-equivalent rope mass, no internal rope nodes; slack shape is unresolved and shown as dashed endpoint connectors. Not original paper results.'
    summary['max_segment_strain']=float(a[:,23:26].max())
    summary['min_endpoint_tension_N']=float(a[:,17:23].min())
    summary['max_endpoint_tension_N']=float(a[:,17:23].max())
    summary['max_slack_segments']=a[:,26:29].max(axis=0).tolist()
    import yaml
    summary['rope_configuration']=yaml.safe_load(Path(rospy.get_param('/sim/rope_params_path')).read_text())
summary['departure_hover_position_m']=home_payload.tolist()
summary['payload_return_error_m']=float(np.linalg.norm(a[-1,1:4]-home_payload))
summary['uav_return_errors_m']=np.linalg.norm(a[-1,8:17].reshape(3,3)-home_uavs,axis=1).tolist()
last_velocity=state['odom'].twist.twist.linear
summary['final_payload_speed_m_s']=float(np.linalg.norm([last_velocity.x,last_velocity.y,last_velocity.z]))
summary['mission_configuration']=mission
summary['returned_to_departure_hover']=bool(summary['payload_return_error_m']<float(mission.get('payload_return_tolerance_m',.03)) and max(summary['uav_return_errors_m'])<float(mission.get('uav_return_tolerance_m',.05)) and summary['final_payload_speed_m_s']<float(mission.get('return_speed_tolerance_m_s',.03)))
(output/'summary.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary,indent=2),flush=True)



# Chinese-labelled exports contain the same recorded numbers, without interpolation.
labels={'t':'任务时间_秒','x':'载荷实际X_米','y':'载荷实际Y_米','z':'载荷实际Z_米','x_des':'载荷参考X_米','y_des':'载荷参考Y_米','z_des':'载荷参考Z_米','tilt_deg':'载荷倾角_度','reference_age_s':'参考消息时差_秒'}
for axis in 'xyz':labels['payload_v'+axis]='载荷速度%s_米每秒'%axis.upper()
for i in range(1,4):
    for axis in ['x','y','z']:labels['uav%d_%s'%(i,axis)]='无人机%d位置%s_米'%(i,axis.upper())
    for axis in ['vx','vy','vz']:labels['uav%d_%s'%(i,axis)]='无人机%d速度%s_米每秒'%(i,axis[-1].upper())
    for k in ['qw','qx','qy','qz']:labels['uav%d_%s'%(i,k)]='无人机%d四元数%s_无量纲'%(i,k)
    for k in ['wx','wy','wz']:labels['uav%d_%s'%(i,k)]='无人机%d机体角速度%s_弧度每秒'%(i,k[-1].upper())
    labels['uav%d_time'%i]='无人机%d消息相对时间_秒'%i
    labels['bottom_tension_%d_N'%i]='绳索%d载荷端拉力_牛'%i
    labels['top_tension_%d_N'%i]='绳索%d无人机端拉力_牛'%i
    labels['max_strain_%d'%i]='绳索%d最大应变_无量纲'%i
    labels['slack_segments_%d'%i]='绳索%d松弛段数量'%i
with (output/'中文采样数据.csv').open('w',newline='',encoding='utf-8-sig') as f:
    writer=csv.writer(f);writer.writerow([labels.get(h,h) for h in headers]);writer.writerows(rows)
notes=['# 圆周运输实验数据','实验编号：'+output.name,'数据性质：数值仿真，不是实测。','trajectory.csv 与 中文采样数据.csv 数值相同，前者供程序读取，后者供人工查看。','summary.json：本次圆周跟踪误差、倾角及绳索诊断指标。','此处记录圆周任务采样，不是完整起飞过程；完整状态见主场景原始消息记录。','## 字段与单位']
notes += ['- `'+h+'`：'+labels.get(h,h) for h in headers]
(output/'数据说明.md').write_text('\n'.join(notes),encoding='utf-8')
(output/'中文结果摘要.json').write_text(json.dumps({'实验名称':'%d圈圆周运输后返回'%turns,'圆周圈数':timing['turns'],'实验编号':output.name,'任务记录开始时间_北京时间':circle_started_at,'结果保存时间_北京时间':datetime.now(timezone(timedelta(hours=8))).isoformat(),'记录样本数':summary['samples'],'位置均方根误差_米':summary['position_rmse_m'],'最大位置误差_米':summary['max_position_error_m'],'载荷最大倾角_度':summary['max_tilt_deg'],'载荷返回起点误差_米':summary['payload_return_error_m'],'三架无人机返回起点误差_米':summary['uav_return_errors_m'],'已返回起飞后悬停位置':summary['returned_to_departure_hover'],'数据性质':'数值仿真'},ensure_ascii=False,indent=2),encoding='utf-8')
print('本次数据保存位置：'+str(output),flush=True)

try:
    from rotor_tm_utils.experiment_evidence import save_evidence,freeze_files
    save_evidence(output,startup_evidence,task_ros_parameters,
                  {'圆周计时':timing,'任务出发状态':task_start_state,
                   '任务脚本保存时版本':freeze_files([Path(__file__),Path(__file__).with_name('circle_mission.py')])})
except Exception as exc:
    (output/'实验快照失败.txt').write_text(repr(exc),encoding='utf-8')
try:
    from stage1_process_evaluation import evaluate_directory
    evaluate_directory(output)
except Exception as exc:
    (output/'全程评价失败.txt').write_text(repr(exc),encoding='utf-8')

# Plot only after all raw files are saved; plotting cannot change acceptance.
try:
    from experiment_plots import save_plots_safely
    plot_files = save_plots_safely(output)
    print('本次生成数据图片：%d张，保存在同一实验文件夹。' % len(plot_files), flush=True)
except Exception as exc:
    (output/'图片生成失败.txt').write_text('图片模块加载或运行失败，原始数据已保存：'+repr(exc),encoding='utf-8')
    print('图片生成失败，原始数据已保存：'+repr(exc),flush=True)

if not summary['returned_to_departure_hover']:raise RuntimeError('Return-to-departure acceptance failed; recorded data retained.')
