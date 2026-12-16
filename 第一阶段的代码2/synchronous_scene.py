"""ROS/RViz bridge for original RotorTM EOM under one authoritative physics clock."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import json,os,signal,socket,subprocess,tempfile,time,shutil,csv,hashlib,sys
from pathlib import Path
import numpy as np
from synchronous_transport import BASE,SOURCE,COMMIT,load_parameters,UpstreamPlant,ControlPolicy,csv_header,diagnostic_header
from figure_eight import FigureEightMission,HoldReference,StartGate
from data_paths import new_run_directory


def experiment_settings():
    settings=json.loads((BASE/'参数设置/当前控制实验.json').read_text(encoding='utf-8'))
    options={'--wind-preview':'风廊','--air-calm':'静风','--air-strong':'强风'}
    for flag,case in options.items():
        if flag in sys.argv:
            settings.update(任务类型='山地圆柱',控制器='spread_integral',非理想条件='local_imu_delay',
                            研究实验配置='参数设置/分部气动'+case+'.json',
                            说明='分部气动'+case+'，延长参考时间，使用有界共同水平反馈。')
            break
    if '--nmpc' in sys.argv:settings['控制器']='coupled_nmpc'
    return settings


def main():
    os.environ.update(ROS_MASTER_URI='http://localhost:11432',ROS_HOSTNAME='localhost',DISABLE_ROS1_EOL_WARNINGS='1')
    with socket.socket() as sock:
        if sock.connect_ex(('127.0.0.1',11432))==0:raise RuntimeError('已有场景占用11432端口，请先在原启动窗口按Ctrl+C结束')
    import rospy,rosbag,yaml,tf2_ros
    from rosgraph_msgs.msg import Clock
    from nav_msgs.msg import Odometry,Path as RosPath
    from geometry_msgs.msg import Point,PoseStamped,TransformStamped
    from visualization_msgs.msg import Marker,MarkerArray
    from std_srvs.srv import Trigger,TriggerResponse
    from rotor_tm_msgs.msg import PositionCommand,FMCommand
    from rotor_tm_utils import utilslib
    from transport_view import follow_actual_payload
    from engineering_profile import stl_triangles
    import xmlrpc.client
    settings=experiment_settings()
    kind=settings['任务类型'];name=settings['控制器'];condition=settings['非理想条件']
    if name not in ['spread_inner_bounded_ff','spread_inner_bounded','spread_inner_aware','spread_constrained','spread_force','spread_filtered','spread_integral','spread_geometric','geometric','integral','mpc','integral_filtered','composite_filtered','allocated_filtered','coupled_nmpc'] or condition not in ['ideal','mass_bias','local_imu_delay','sensor_delay']:raise ValueError('无效控制器或条件')
    dt=float(settings['物理积分步_秒']);substeps=int(round(.01/dt))
    if dt<=0 or substeps<1 or abs(substeps*dt-.01)>1e-12:raise ValueError('积分步须正且整除0.01秒')
    from profile_selection import profile_pair
    true_profile,profile=profile_pair(settings)
    pp,pu=load_parameters(true_profile);cp,cu=load_parameters(profile)
    if condition=='mass_bias':pp.mass*=1.15;pp.I*=1.15;pp.invI=np.linalg.inv(pp.I)
    from research_experiment import apply_experiment,make_actuators
    experiment_path=settings.get('研究实验配置')
    experiment=json.loads((BASE/experiment_path).read_text(encoding='utf-8')) if experiment_path else {}
    effective=apply_experiment(pp,pu,cp,cu,experiment)
    from research_experiment import configure_bandwidth,configure_outer_bandwidth
    configure_bandwidth(cu,experiment.get('控制带宽',{}))
    configure_outer_bandwidth(cp,experiment.get('控制带宽',{}))
    plant=UpstreamPlant(pp,pu);n=pp.nquad
    actuators=make_actuators(experiment.get('执行器',{}),pp,pu,plant.model.uav_F)
    policy=ControlPolicy(name,cp,cu,condition in ['sensor_delay','local_imu_delay'],condition=='local_imu_delay')
    policy.integral.gain=float(experiment.get('控制带宽',{}).get('积分增益_每三次方秒',policy.integral.gain))
    if experiment.get('延迟姿态预测'):
        if policy.filter is None:raise ValueError('延迟姿态预测要求启用有延迟的反馈工况')
        policy.filter.attitude_prediction=experiment['延迟姿态预测']
    from mountain_profile import configure_case
    baseline=configure_case(experiment,true_profile,profile,pp,pu,cp,cu,policy)
    from mountain_profile import flight_sensor
    sensor=flight_sensor(experiment,policy,settings['随机种子']) if baseline else None
    environment=None;environment_rows=[]
    if kind=='山地圆柱':
        from mountain_mission import make_mountain_mission
        task=json.loads((BASE/'参数设置/运输任务/山地圆柱运输任务.json').read_text(encoding='utf-8'))
        mission,environment=make_mountain_mission(task)
        if '箱体阻力系数' in experiment:
            from mountain_physics import set_drag
            set_drag(environment,experiment)
        if experiment.get('风区预瞄'):
            from wind_preview import WindPreview
            if policy.impulse or policy.structure is None:raise ValueError('预瞄是独立候选')
            mission=WindPreview(mission,environment.config['廊道扰动'],cp,cu,experiment['风区预瞄'])
            if experiment['风区预瞄'].get('启用绳向预瞄',True):policy.preview=mission
    elif kind=='三维廊道':
        from corridor_environment import make_mission
        task=json.loads((BASE/'参数设置/运输任务/三维廊道任务.json').read_text(encoding='utf-8'))
        mission,environment=make_mission(task)
    elif kind=='八字':
        task=json.loads((BASE/'参数设置/运输任务/当前运输任务.json').read_text(encoding='utf-8'))
        mission=FigureEightMission(task['X幅值_米'],task['Y幅值_米'],task['请求峰值速度_米每秒'],task['加速度限制_米每二次方秒'],task['jerk限制_米每三次方秒'],task['完整八字圈数'],task['终点保持_秒'])
    elif kind=='已知障碍规划':
        from known_obstacle_mission import make_known_obstacle_mission
        task=json.loads((BASE/'参数设置/运输任务/已知障碍规划任务.json').read_text(encoding='utf-8'))
        mission,environment=make_known_obstacle_mission(task,pp)
    else:raise ValueError('未识别任务类型')
    departure=getattr(mission,'initial_position',None)
    if departure is not None:
        plant.state.reshape(-1,13)[:,:3]+=departure
    out=None;bag=None;rows=[];feedback_rows=[];diagnostics=[];allocation_rows=[];core=None;rviz=None;started_at=None;failure=None;done=False
    from force_measurements import SimulatedLoadCells
    load_cells=SimulatedLoadCells(seed=settings['随机种子']+100000,noise=0. if condition in ['ideal','mass_bias'] else .5)
    gate=StartGate();history=[];rng=np.random.default_rng(settings['随机种子']);step=0;clock=0.;bag_path=None
    try:
        core=subprocess.Popen(['roscore','-p','11432'],stdout=subprocess.DEVNULL,stderr=subprocess.STDOUT,start_new_session=True)
        for _ in range(100):
            try:xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']).getPid('/synchronous_scene');break
            except Exception:time.sleep(.1)
        rospy.set_param('/use_sim_time',True)
        rospy.init_node('synchronous_rotortm',disable_signals=True)
        clocks=rospy.Publisher('/clock',Clock,queue_size=1)
        loadpub=rospy.Publisher('/payload/odom',Odometry,queue_size=1)
        names=[u.uav_name+str(i+1) for i,u in enumerate(pu)]
        uavpub=[rospy.Publisher('/'+s+'/odom',Odometry,queue_size=1) for s in names]
        commands=[rospy.Publisher('/controller_%d/%s/fm_cmd'%(i+1,s),FMCommand,queue_size=1) for i,s in enumerate(names)]
        reference=rospy.Publisher('/payload/des_traj',PositionCommand,queue_size=1)
        markerpub=rospy.Publisher('/transport/markers',MarkerArray,queue_size=1)
        static_pub=rospy.Publisher('/transport/static_markers',MarkerArray,queue_size=1,latch=True)
        pathpub=rospy.Publisher('/payload/path',RosPath,queue_size=1)
        tf=tf2_ros.TransformBroadcaster()
        def begin(req):
            success,message=gate.request()
            return TriggerResponse(success=success,message=message)
        service=rospy.Service('/transport/start',Trigger,begin)
        view=yaml.safe_load((SOURCE/'rotor_tm_sim/launch/rviz_config_ukf_vio.rviz').read_text())
        view=follow_actual_payload(view);view['Window Geometry'].update(Width=1100,Height=760,X=60,Y=60)
        if environment is not None:
            camera=view['Visualization Manager']['Views']['Current'];camera['Distance']=22.;camera['Focal Point']={'X':0.,'Y':0.,'Z':1.5}
            for display in view['Visualization Manager'].get('Displays',[]):
                if display.get('Class')=='rviz/Grid':display['Plane Cell Count']=100;display['Cell Size']=1.
            if hasattr(environment,'terrain'):
                camera['Distance']=30.
                for display in view['Visualization Manager'].get('Displays',[]):
                    if display.get('Class')=='rviz/Grid':display['Plane Cell Count']=100;display['Cell Size']=5.;display['Offset']={'X':0.,'Y':0.,'Z':environment.terrain['底高_米']}
        view['Visualization Manager']['Displays'].append({
            'Class':'rviz/MarkerArray', 'Name':'Terrain and obstacles',
            'Enabled':True, 'Value':True, 'Marker Topic':'/transport/static_markers',
        })
        view['Window Geometry'].pop('QMainWindow State',None)
        fd,viewname=tempfile.mkstemp(suffix='.rviz');os.close(fd)
        Path(viewname).write_text(yaml.safe_dump(view),encoding='utf-8')
        rviz=subprocess.Popen(['rviz','-d',viewname],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,start_new_session=True)
        payload_spec=yaml.safe_load((true_profile.parent/'payload.yaml').read_text(encoding='utf-8'))
        mesh=payload_spec.get('mesh_path','')
        if mesh.startswith('package://'):
            mesh_path=SOURCE/'rotor_tm_sim/mesh/triangular_payload.STL'
        else:
            mesh_path=Path(mesh)
            if not mesh_path.is_absolute():mesh_path=true_profile.parent/mesh_path
        triangles=stl_triangles(mesh_path)
        points=[Point(*map(float,p)) for p in np.concatenate([triangles,triangles[:,::-1,:]]).reshape(-1,3)]
        vehicle_points=[]
        if environment is not None:
            arms=pp.vehicle_geometry.get('机臂数',6)
            if arms==4:
                dims=np.asarray(pp.vehicle_geometry['无人机展开尺寸_米']);rad=pp.vehicle_geometry['旋翼半径_米'];cx,cy=(dims[:2]-2*rad)/2
                centers=np.array([[cx,cy,0],[-cx,cy,0],[-cx,-cy,0],[cx,-cy,0]])
                centers*=pp.vehicle_geometry['轴距_米']/(2*np.linalg.norm(centers[0]))
            else:centers=[pp.vehicle_geometry.get('轴距_米',1.133)/2*np.array([np.cos(angle),np.sin(angle),0.]) for angle in np.arange(arms)*2*np.pi/arms]
            for center in centers:
                vehicle_points.extend([Point(0,0,0),Point(*map(float,center))])
                for a,b in zip(np.linspace(0,2*np.pi,25)[:-1],np.linspace(0,2*np.pi,25)[1:]):
                    vehicle_points.extend([Point(*map(float,center+pp.vehicle_geometry.get('旋翼半径_米',.267)*np.array([np.cos(a),np.sin(a),0]))),Point(*map(float,center+pp.vehicle_geometry.get('旋翼半径_米',.267)*np.array([np.cos(b),np.sin(b),0])))])
        terrain_points=[]
        if environment is not None and hasattr(environment,'terrain'):
            from mountain_mission import height
            bounds=environment.config['地图范围_米'];xx=np.linspace(bounds[0],bounds[3],94);yy=np.linspace(bounds[1],bounds[4],50)
            for i in range(len(xx)-1):
                for j in range(len(yy)-1):
                    corners=np.array([[xx[i],yy[j]],[xx[i+1],yy[j]],[xx[i+1],yy[j+1]],[xx[i],yy[j+1]]]);zz=height(corners,environment.terrain)
                    for k in [0,1,2,0,2,3]:terrain_points.append(Point(float(corners[k,0]),float(corners[k,1]),float(zz[k])))
        static_markers=MarkerArray()
        if environment is not None:
            for i,box in enumerate(environment.obstacles):
                lo,hi=np.asarray(box);center=(lo+hi)/2
                m=Marker();m.header.frame_id='simulator';m.header.stamp=rospy.Time(0);m.id=200+i;m.type=1;m.pose.orientation.w=1.
                m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,center)
                m.scale.x,m.scale.y,m.scale.z=map(float,hi-lo);m.color.r=m.color.g=m.color.b=.4;m.color.a=.45
                static_markers.markers.append(m)
        if environment is not None and hasattr(environment,'cylinders'):
            for i,(cx,cy,r,z0,z1) in enumerate(environment.cylinders):
                m=Marker();m.header.frame_id='simulator';m.header.stamp=rospy.Time(0);m.id=300+i;m.type=3;m.pose.orientation.w=1.;m.pose.position.x=cx;m.pose.position.y=cy;m.pose.position.z=(z0+z1)/2;m.scale.x=m.scale.y=2*r;m.scale.z=z1-z0;m.color.r=.5;m.color.g=.35;m.color.a=.7;static_markers.markers.append(m)
        if terrain_points:
            m=Marker();m.header.frame_id='simulator';m.header.stamp=rospy.Time(0);m.id=400;m.type=11;m.pose.orientation.w=1.;m.scale.x=m.scale.y=m.scale.z=1.;m.points=terrain_points;m.color.r=.35;m.color.g=.5;m.color.b=.25;m.color.a=.65;static_markers.markers.append(m)
        if environment is not None and '山顶交付区' in environment.config:
            pad=environment.config['山顶交付区'];m=Marker();m.header.frame_id='simulator';m.header.stamp=rospy.Time(0);m.id=401;m.type=1;m.pose.orientation.w=1.
            m.pose.position.x,m.pose.position.y=pad['中心XY_米'];m.pose.position.z=pad['地面高度_米']+.015
            m.scale.x,m.scale.y=pad['尺寸XY_米'];m.scale.z=.03;m.color.r=.85;m.color.g=.75;m.color.b=.25;m.color.a=1.;static_markers.markers.append(m)
        if (environment is not None and '随机阵风' in environment.config.get('廊道扰动',{})
                and (not hasattr(environment,'air') or environment.air.gain>0)):
            lo,hi=np.asarray(environment.config['廊道扰动']['区域_米'],float)
            wind=Marker()
            wind.header.frame_id='simulator';wind.id=402;wind.type=Marker.LINE_LIST
            wind.pose.orientation.w=1.;wind.scale.x=.16
            wind.color.g=.65;wind.color.b=.85;wind.color.a=.75
            for axis in range(3):
                sides=[j for j in range(3) if j!=axis]
                for first in (lo[sides[0]],hi[sides[0]]):
                    for second in (lo[sides[1]],hi[sides[1]]):
                        start=lo.copy();start[sides]=[first,second]
                        end=start.copy();end[axis]=hi[axis]
                        wind.points.extend([Point(*map(float,start)),Point(*map(float,end))])
            static_markers.markers.append(wind)
        if static_markers.markers:
            static_pub.publish(static_markers)
        actual_path=RosPath();actual_path.header.frame_id='simulator'
        limits=actuators.limits if actuators is not None else np.array([u.maxF for u in pu]);last_print=0
        print('同步场景已启动，只保持悬停；实时窗口按约四分之一仿真速度播放。点击开始运输.cmd执行当前配置路线。控制器：'+name+'，条件：'+condition,flush=True)
        if sensor is not None:
            print('当前实验文件',experiment_path,'参考时间',round(mission.duration,2),'秒',flush=True)
            print('山地非理想场景就绪，位置噪声 %.1f mm，速度噪声 %.3f m/s，通信延迟 %.0f ms，执行器响应 %.0f ms。' %
                  (sensor.position_std*1000,sensor.velocity_std,sensor.delay*1000,actuators.tau*1000),flush=True)
        while not rospy.is_shutdown():
            if rviz.poll() is not None:
                if rviz.returncode:raise RuntimeError('RViz 已异常退出，请检查 WSLg 显示环境')
                break
            wall_start=time.monotonic()
            stamp=rospy.Time.from_sec(1.+clock)
            clocks.publish(Clock(clock=stamp))
            if gate.event.is_set() and started_at is None:
                started_at=clock
                plant.integration.samples=[]
                out=new_run_directory(BASE.parent/'数据','同步交互运输')
                if policy.nmpc is not None:
                    from nmpc_policy import write_records
                    warm=out/'任务前NMPC等待记录';warm.mkdir()
                    write_records(warm,policy)
                    (warm/'说明.md').write_text('任务尚未开始，任务时间固定为0；本目录仅记录初始化/悬停求解，不计入运输统计。',encoding='utf-8')
                    policy.nmpc_records=[];policy.nmpc_plans=[];policy.nmpc_tracking=[]
                    policy.nmpc_force_update=True
                    policy.nmpc.bias_records=[]
                    policy.cpu_records=[]
                config={'构型':{'n':n},'控制实验设置':settings,'任务':mission.summary(),'模型':'直接调用RotorTM原始EOM；统一物理时间与/clock，原生solve_ivp/RK23与绳事件，适配控制时钟，不修改原方程',
                    '物理推进':plant.integration.metadata(),'真实载荷质量_千克':pp.mass,'控制器估计载荷质量_千克':cp.mass,'上游提交':COMMIT,
                    '上游模型SHA256':hashlib.sha256((SOURCE/'rotor_tm_sim/src/rotor_tm_sim/simulation_base.py').read_bytes()).hexdigest(),
                    '参数组':json.loads(profile.read_text(encoding='utf-8')),
                    '真实参数组':json.loads(true_profile.read_text(encoding='utf-8')),
                    '真实配置文件快照':{f.name:yaml.safe_load(f.read_text(encoding='utf-8')) for f in sorted(true_profile.parent.glob('*.yaml'))},
                    '参数':{'mechanism':yaml.safe_load((true_profile.parent/'mechanism.yaml').read_text()),'payload':yaml.safe_load((true_profile.parent/'payload.yaml').read_text())},
                    '无人机参数':{u.uav_name:yaml.safe_load((profile.parent/(u.uav_name+'.yaml')).read_text()) for u in pu},
                    '总推力已裁剪':True,'边界':'无单桨混控；已接原生几何松紧事件，未验证松绳恢复控制；无环境碰撞动力学或真实风场；物理时间不是运行耗时，误差真实记录'}
                config.update(起始真实状态=plant.state.tolist(),等待物理时间_秒=clock,
                              积分器起始状态=policy.integral.value.tolist(),实验器SHA256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
                config['配置文件快照']={f.name:yaml.safe_load(f.read_text(encoding='utf-8')) for f in sorted(profile.parent.glob('*.yaml'))}
                config['实际通信反馈']=sensor.configuration() if sensor else None;config['统一基准']=baseline;config['研究实验配置']=experiment;config['实际生效参数']=effective
                config['执行器模型']=dict(启用=actuators is not None,逐机可用推力上限_牛=limits.tolist() if actuators is not None else None)
                config['模拟测力接口']={'坐标':'世界系，作用于载荷','采样周期_秒':.01,'噪声标准差_牛':load_cells.noise,'量程_牛':load_cells.range,'最小有效拉力_牛':load_cells.minimum,'说明':'模拟测力；物理时间减去等待物理时间即任务时间；不等同实测传感器'}
                config['受力反馈候选']={'启用':policy.force_feedback is not None,'比例增益':.1,'限幅_牛':10.,'变化率_牛每秒':100.,'超时_秒':.05}
                config['积分是否实际启用']=name in ['spread_inner_bounded_ff','spread_inner_bounded','spread_inner_aware','spread_constrained','spread_force','spread_integral','integral','integral_filtered','composite_filtered','allocated_filtered']
                config['NMPC设置']=policy.nmpc.configuration() if policy.nmpc else None
                config['约束分配设置']=dict(cone_degrees=policy.allocator.cone_degrees,min_vertical=policy.allocator.min_vertical,budget_ratio=policy.allocator.budget_ratio) if policy.allocator else None
                config['外部控制源码SHA256']={name:hashlib.sha256(source_file(name).read_bytes()).hexdigest() for name in ['synchronous_transport.py','allocated_geometric.py','constrained_allocation.py','control_candidates.py','coupled_prediction.py','coupled_nmpc.py','nmpc_policy.py','native_propagation.py','disturbance_observer.py','spread_formation.py','mountain_mission.py','corridor_environment.py','profile_selection.py','native_wrench.py','mountain_physics.py','mountain_profile.py','mountain_feedback.py','impulse_compensation.py','wind_preview.py','force_measurements.py','tension_feedback.py','norm_allocation.py','native_inner_force.py','actuator_dynamics.py','research_experiment.py','basic_transport.py','known_obstacle_mission.py','artificial_potential.py','wind_course.py']}
                config['控制器源码SHA256']=hashlib.sha256((source_file('control_candidates.py')).read_bytes()).hexdigest()
                config['控制候选参数']=dict(Ki=policy.integral.gain,补偿上限_米每二次方秒=policy.integral.limit,
                                               复合系数_每秒=getattr(policy.integral,'c',None))
                (out/'初始参数与来源.json').write_text(json.dumps(config,ensure_ascii=False,indent=2),encoding='utf-8')
                fd,bag_path=tempfile.mkstemp(suffix='.bag');os.close(fd);bag=rosbag.Bag(bag_path,'w')
                print('开始当前运输任务；数据目录：'+str(out),flush=True)
            t=0. if started_at is None else clock-started_at
            if environment is not None:
                fext,mext=environment.apply(plant,t)
                hits=environment.collision(plant.state,pp,pp.vehicle_geometry['无人机保守球半径_米'],np.linalg.norm(pp.vehicle_geometry['箱体尺寸_米'])/2)
                if started_at is not None and step%5==0:environment_rows.append([t,*fext,*mext,len(hits),*plant.model.ext_force,*plant.model.ext_torque])
                if started_at is not None and step%5==0 and hasattr(environment,'air'):environment.air.record(t)
                if hits:raise RuntimeError('几何安全筛查停止:'+','.join(hits))
            active=HoldReference() if started_at is None and departure is None else mission
            x=plant.state.copy();ref=active.sample(t);measured=x.copy()
            age=.04 if condition in ['sensor_delay','local_imu_delay'] else 0.
            if sensor is not None:
                packet=sensor.sample(step,x.reshape(-1,13))
                feedback=packet.feedback.ravel().copy()
                age=packet.time-packet.source_time
                policy.filter.delay=age
            else:
                if condition in ['sensor_delay','local_imu_delay']:
                    for k in range(n+1):
                        measured[13*k:13*k+3]+=rng.normal(0,.005,3);measured[13*k+3:13*k+6]+=rng.normal(0,.02,3)
                history.append(measured)
                if len(history)>6:history.pop(0)
                feedback=history[max(0,len(history)-5)].copy() if condition in ['sensor_delay','local_imu_delay'] else measured
                if condition=='local_imu_delay':
                    for k in range(1,n+1):feedback[13*k+6:13*k+13]=measured[13*k+6:13*k+13]
            force_packet=load_cells.sample(plant,step*.01)
            forces,moments=policy.command(feedback,active,t,step,force_packet)
            raw_forces=forces.copy();forces=np.clip(forces,0,limits);limited_forces=forces.copy()
            if actuators is not None:forces,moments=actuators.step(raw_forces,moments,.01,clock)
            policy.previous_saturation=bool(np.any(abs(limited_forces-raw_forces)>1e-10) or (actuators is not None and actuators.saturated))
            policy.notify_applied(forces)
            plant.model.uav_F=forces;plant.model.uav_M=moments.T
            # Draw at a regular wall-clock pace while the original controller and
            # integrator continue to use their fixed simulation time steps.
            if markerpub.get_num_connections() or (bag is not None and step%2==0):
                markers=MarkerArray()
                for k in range(n+1):
                    s=x[13*k:13*(k+1)];m=Marker();m.header.frame_id='simulator';m.header.stamp=stamp;m.id=k
                    m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,s[:3])
                    m.pose.orientation.w,m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z=map(float,s[6:10])
                    m.color.a=1.
                    if k==0:
                        m.type=11;m.points=points;m.scale.x=m.scale.y=m.scale.z=1.
                        m.color.r,m.color.g,m.color.b=.95,.45,.08;m.colors=[m.color]*len(points)
                    else:
                        if environment is None:
                            m.type=10;m.mesh_resource='package://rotor_tm/mesh/uav/hummingbird.mesh';m.scale.x=m.scale.y=m.scale.z=.5
                        else:
                            # Schematic projected rotors: official wheelbase, conservative envelope checked separately.
                            m.type=5;m.scale.x=.035
                            m.points=vehicle_points
                        m.color.b=1.
                    markers.markers.append(m)
                R=utilslib.QuatToRot(x[6:10]);cables=Marker();cables.header.frame_id='simulator';cables.header.stamp=stamp;cables.id=n+2;cables.type=5
                cables.pose.orientation.w=1.;cables.scale.x=.04 if environment is not None else .008;cables.color.r=cables.color.g=cables.color.b=.08;cables.color.a=1. # Display width only, not a measured rope diameter.
                angles=[]; tensions=[]
                for i in range(n):
                    attachment=x[:3]+R@pp.rho_vec_list[:,i]
                    vehicle=x[13*(i+1):13*(i+1)+3]
                    delta=vehicle-attachment
                    tensions.append(f'{force_packet.forces[i]@delta/np.linalg.norm(delta):.1f}' if force_packet.valid[i] else '--')
                    angles.append(np.degrees(np.arctan2(np.linalg.norm(delta[:2]),delta[2])))
                    cables.points.extend([Point(*map(float,attachment)),Point(*map(float,vehicle))])
                markers.markers.append(cables)
                label=Marker();label.header=cables.header;label.id=n+3;label.type=Marker.TEXT_VIEW_FACING
                label.pose.orientation.w=1.
                label.pose.position=Point(*map(float,x[:3]+[0.,0.,max(pp.cable_length)+1.]))
                label.scale.z=.6 if environment is not None else .16
                label.color.a=1.
                tilt=np.degrees(np.arctan2(np.linalg.norm(R[:2,2]),R[2,2]))
                angle_text=' / '.join(f'{angle:.1f}' for angle in angles)
                pitch=np.degrees(np.arctan2(-R[2,0],np.linalg.norm(R[:2,0])))
                label.text=f'Sim {t:.2f}s | Box tilt {tilt:.2f} deg | Pitch {pitch:+.2f} deg\nCable angles from vertical: {angle_text} deg'
                if environment is not None:
                    label.text+=f'\nPayload speed {np.linalg.norm(x[3:6]):.2f} m/s | Rate {np.degrees(np.linalg.norm(x[10:13])):.1f} deg/s'
                    if hasattr(environment,'air'):
                        air=environment.air
                        label.text+=f'\nLocal wind {np.linalg.norm(air.wind):.2f} m/s | Box drag {np.linalg.norm(air.box):.2f} N'
                        label.text+=f'\nMax UAV drag {np.linalg.norm(air.bodies,axis=1).max():.2f} N | Max line drag {np.linalg.norm(air.lines,axis=1).max():.3f} N'
                    else:
                        label.text+=f'\nApplied load force: {np.linalg.norm(fext):.1f} N'
                if sensor is not None:
                    phase='HOVER' if started_at is None else ('END' if done else 'FLIGHT')
                    label.text=f'NON-IDEAL  |  {phase}  |  {sensor.delay*1000:.0f} ms delay  |  {actuators.tau*1000:.0f} ms lag\n'+label.text
                    label.text+='\nTension sensors (N)  '+' / '.join(tensions)
                    utilization=raw_forces/limits
                    worst=int(np.argmax(utilization))
                    label.text+=f'\nUAV {worst+1} request {raw_forces[worst]:.0f} / {limits[worst]:.0f} N | Sim margin {100*(1-utilization[worst]):+.1f}%'
                    if np.any(raw_forces>limits) or np.any(raw_forces<0):
                        label.text+=' | CLIPPED'
                        label.color.r=1.
                    label.scale.z=.39 if hasattr(environment,'air') else .43
                markers.markers.append(label)
                markerpub.publish(markers)
                if bag is not None and step%2==0:bag.write('/transport/markers',markers,stamp)
                trans=TransformStamped();trans.header.stamp=stamp;trans.header.frame_id='simulator';trans.child_frame_id='transport_camera'
                trans.transform.translation.x,trans.transform.translation.y,trans.transform.translation.z=map(float,x[:3]);trans.transform.rotation.w=1.;tf.sendTransform(trans)
            if step%5==0:
                if started_at is not None and not done:plant.integration.sample(t,x)
                def publish(topic,pub,msg):
                    pub.publish(msg)
                    if bag is not None:bag.write(topic,msg,stamp)
                for k in range(n+1):
                    s=x[13*k:13*(k+1)];msg=Odometry();msg.header.stamp=stamp;msg.header.frame_id='simulator'
                    msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z=map(float,s[:3])
                    msg.pose.pose.orientation.w,msg.pose.pose.orientation.x,msg.pose.pose.orientation.y,msg.pose.pose.orientation.z=map(float,s[6:10])
                    msg.twist.twist.linear.x,msg.twist.twist.linear.y,msg.twist.twist.linear.z=map(float,s[3:6])
                    msg.twist.twist.angular.x,msg.twist.twist.angular.y,msg.twist.twist.angular.z=map(float,s[10:13])
                    publish('/payload/odom' if k==0 else '/'+names[k-1]+'/odom',loadpub if k==0 else uavpub[k-1],msg)
                desired=PositionCommand();desired.header.stamp=stamp;desired.quaternion.w=1.
                for target,value in zip([desired.position,desired.velocity,desired.acceleration,desired.jerk],ref):target.x,target.y,target.z=map(float,value)
                publish('/payload/des_traj',reference,desired)
                for i in range(n):
                    cmd=FMCommand();cmd.header.stamp=stamp;cmd.thrust=float(forces[i]);cmd.moments.x,cmd.moments.y,cmd.moments.z=map(float,moments[i])
                    publish('/controller_%d/%s/fm_cmd'%(i+1,names[i]),commands[i],cmd)
                if started_at is not None and not done:
                    q=x[6:10];tilt=np.degrees(np.arccos(np.clip(1-2*(q[1]**2+q[2]**2),-1,1)))
                    row=[t,*x[:3],*ref[0],tilt,*q,*x[3:6],*ref[1]]
                    for i in range(n):row.extend([*x[13*(i+1):13*(i+2)],forces[i],*moments[i],age])
                    rows.append(row);feedback_rows.append([t,*x[:6],*feedback[:6],*policy.last_feedback[:6]])
                    diagnostics.append(policy.diagnostic_row(t,x,pp,raw_forces,forces))
                    if policy.last_allocation is not None:
                        from allocated_geometric import allocation_row
                        allocation_rows.append(allocation_row(t,policy.last_allocation,raw_forces,forces,limits))
                    pose=PoseStamped();pose.header=desired.header;pose.header.frame_id='simulator'
                    pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=map(float,x[:3]);pose.pose.orientation.w=1.
                    actual_path.header.stamp=stamp;actual_path.poses.append(pose)
                    if step%20==0 or t>=mission.duration:
                        pathpub.publish(actual_path)
                if started_at is not None and t>=mission.duration and not done:
                    if environment is not None:
                        with (out/'廊道扰动与几何检查.csv').open('w',encoding='utf-8-sig',newline='') as f:
                            w=csv.writer(f);w.writerow(['任务时间_秒']+['外力世界系'+a+'_牛' for a in 'XYZ']+['外力矩机体系'+a+'_牛米' for a in 'XYZ']+['保守碰撞数']+['原生外力字段'+a+'_牛' for a in 'XYZ']+['原生外力矩字段'+a+'_牛米' for a in 'XYZ']);w.writerows(environment_rows)
                    done=True;gate.finish();bag.close();bag=None;shutil.copyfile(bag_path,str(out/'RotorTM原始话题.bag'));os.unlink(bag_path)
                    load_cells.save(out/'挂点测力反馈.csv')
                    if hasattr(environment,'air') and environment.air.rows:environment.air.save(out)
                    if policy.impulse is not None:policy.impulse.save(out/'冲量补偿.csv')
                    if actuators is not None:actuators.save(out/'执行器请求与实际.csv')
                    if policy.force_feedback is not None:policy.force_feedback.save(out/'受力反馈修正.csv')
                    save(out,rows,feedback_rows,n,None,diagnostics,allocation_rows,policy,plant.integration)
                    if baseline:
                        from assess_stage_completion import evaluate
                        stage=evaluate(out)
                        print('阶段验收',stage['通过'],[k for k,v in stage['各项'].items() if not v],flush=True)
                    print('任务结束，已保存真实数据与图片。场景保持；重新实验请Ctrl+C退出再启动。',flush=True)
            if not np.isfinite(x).all():raise RuntimeError('物理状态非有限，停止并保留失败记录')
            if started_at is not None and int(t)//10>last_print:print('物理任务时间',round(t,2),flush=True);last_print=int(t)//10
            for sub in range(substeps):plant.step(clock+sub*dt,dt)
            clock+=.01;step+=1
            time.sleep(max(0,.04-(time.monotonic()-wall_start)))
    except KeyboardInterrupt:pass
    except Exception as exc:failure=repr(exc);raise
    finally:
        if out is not None and not done:
            load_cells.save(out/'挂点测力反馈.csv')
            if hasattr(environment,'air') and environment.air.rows:environment.air.save(out)
            if policy.impulse is not None:policy.impulse.save(out/'冲量补偿.csv')
            if actuators is not None:actuators.save(out/'执行器请求与实际.csv')
            if policy.force_feedback is not None:policy.force_feedback.save(out/'受力反馈修正.csv')
        if bag is not None:
            bag.close()
            if out is not None:shutil.copyfile(bag_path,str(out/'RotorTM原始话题.bag'))
            os.unlink(bag_path)
        if out is not None and environment is not None and not done:
            with (out/'廊道扰动与几何检查.csv').open('w',encoding='utf-8-sig',newline='') as f:
                w=csv.writer(f);w.writerow(['任务时间_秒']+['外力世界系'+a+'_牛' for a in 'XYZ']+['外力矩机体系'+a+'_牛米' for a in 'XYZ']+['保守碰撞数']+['原生外力字段'+a+'_牛' for a in 'XYZ']+['原生外力矩字段'+a+'_牛米' for a in 'XYZ']);w.writerows(environment_rows)
            from simple_results import publish_safely
            publish_safely(out)
        if out is not None and not done:save(out,rows,feedback_rows,n,failure or '中途结束，未完成任务',diagnostics,allocation_rows,policy,plant.integration)
        for process in [rviz,core]:
            if process is not None:
                try:os.killpg(process.pid,signal.SIGINT);process.wait(timeout=8)
                except (ProcessLookupError,subprocess.TimeoutExpired):
                    try:os.killpg(process.pid,signal.SIGTERM)
                    except ProcessLookupError:pass
        if 'viewname' in locals():
            try:os.unlink(viewname)
            except FileNotFoundError:pass


def save(out,rows,feedback,n,failure,diagnostics=None,allocation=None,policy=None,integration=None):
    if integration is not None:integration.write(out)
    if policy is not None and policy.nmpc is not None and hasattr(policy.nmpc,'last_failure'):
        (out/'NMPC失败现场.json').write_text(json.dumps(policy.nmpc.last_failure,ensure_ascii=False,indent=2),encoding='utf-8')
    if policy is not None:
        from nmpc_policy import write_records
        write_records(out,policy)
    if allocation:
        from allocated_geometric import allocation_header
        with (out/'分配可行性.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f);w.writerow(allocation_header());w.writerows(allocation)
    if diagnostics:
        with (out/'控制误差诊断.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f);w.writerow(diagnostic_header(n));w.writerows(diagnostics)
    with (out/'中文采样数据.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(csv_header(n));w.writerows(rows)
    with (out/'载荷反馈与估计.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['任务时间_秒']+[k+a for k in ['真实','延迟测量','控制器估计'] for a in ['位置X_米','位置Y_米','位置Z_米','速度X_米每秒','速度Y_米每秒','速度Z_米每秒']]);w.writerows(feedback)
    result={'异常':failure,'样本数':len(rows),'数据时间':'物理积分与参考共用同一时间；非墙钟速度','完成':failure is None}
    if rows:
        a=np.asarray(rows);err=np.linalg.norm(a[:,1:4]-a[:,4:7],axis=1)
        result.update(位置RMSE_米=float(np.sqrt(np.mean(err**2))),最大误差_米=float(err.max()),末段误差_米=float(err[-1]))
    if rows and integration is not None:
        snapshot=json.loads((out/'初始参数与来源.json').read_text(encoding='utf-8'))
        if snapshot.get('统一基准'):
            trace=np.loadtxt(out/'执行器请求与实际.csv',delimiter=',',skiprows=1,ndmin=2)
            trace=trace[trace[:,0]>=snapshot['等待物理时间_秒']-1e-8]
            result.update(最大位置误差_米=float(err.max()),载荷倾角峰值_度=float(a[:,7].max()),
                          实际速度峰值_米每秒=float(np.linalg.norm(a[:,12:15],axis=1).max()),
                          总推力裁剪次数=int(np.count_nonzero(abs(trace[:,1:4]-trace[:,4:7])>1e-10)),
                          上游源码未改变=hashlib.sha256(integration.path.read_bytes()).hexdigest()==snapshot['上游模型SHA256'])
    (out/'结果摘要.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    (out/'实验说明.md').write_text('# 同步交互运输\n\n'+json.dumps(result,ensure_ascii=False,indent=2)+'\n\n原生协同积分与几何松紧事件；真实状态由原版EOM计算，未设置到参考上。总推力裁剪不是完整单桨混控。路径地图为研究假设，尚无全几何碰撞动力学。',encoding='utf-8')
    if rows:
        from upstream_analysis import analyze
        try:
            analyze(out)
            if policy is not None and policy.nmpc is not None:
                from nmpc_report import export_nmpc_report
                export_nmpc_report(out)
        except Exception as exc:(out/'图片生成失败.txt').write_text(repr(exc),encoding='utf-8')
    if rows:
        try:
            from plot_force_feedback import plot
            plot(out)
        except Exception as exc:(out/'测力图生成失败.txt').write_text(repr(exc),encoding='utf-8')
    from simple_results import publish_safely
    publish_safely(out)


if __name__=='__main__':
    def stop(signum,frame):raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGHUP,stop)
    if '--headless' in sys.argv:
        from synchronous_transport import run
        from types import SimpleNamespace
        s=experiment_settings()
        task=json.loads((BASE/'参数设置/运输任务/当前运输任务.json').read_text(encoding='utf-8'))
        from scene_configuration import headless_arguments
        out,result=run(headless_arguments(s,task,BASE))
        if '--replay' in sys.argv:
            from large_transport_replay import make_replay
            try:
                make_replay(out)
            except (OSError, KeyError, ValueError, TypeError) as exc:
                print(f'回放未生成：{exc}。请查看保留的计算记录：{out}',flush=True)
        raise SystemExit(1 if result.get('异常') else 0)
    else:main()
