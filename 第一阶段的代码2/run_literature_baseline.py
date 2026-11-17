"""Run pinned upstream equations/controller with external logging only."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import argparse,csv,json,os,signal,subprocess,tempfile,time,hashlib,socket,threading,queue,shutil
import xml.etree.ElementTree as ET
from pathlib import Path
for variable in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS']:os.environ[variable]='1'
import numpy as np
import yaml
from literature_basis import BASE,SOURCE,COMMIT,SCENARIOS,scenario_spec,validate_inertia
from data_paths import new_run_directory


def load_external_profile(path):
    path=Path(path).resolve()
    profile=json.loads(path.read_text(encoding='utf-8'))
    return profile,{k:(path.parent/v).resolve() for k,v in profile['文件'].items()},path.parent

def main(clock_session=None):
    ap=argparse.ArgumentParser();ap.add_argument('--scenario',default='triple_rigid',choices=list(SCENARIOS))
    ap.add_argument('--unmanaged-clock',action='store_true',help='仅诊断：跳过WSL时间源冲突保护，不用于可靠性验证')
    ap.add_argument('--profile',type=Path,help='外部资料驱动配置，不改原版参数文件')
    ap.add_argument('--mission',type=Path,help='独立运输任务JSON；只替换参考源，不修改原版物理模型')
    ap.add_argument('--wait-for-start',action='store_true',help='启动只悬停；等待/transport/start服务后开始记录运输')
    ap.add_argument('--port',type=int,default=11431);ap.add_argument('--visual',action='store_true')
    ap.add_argument('--hybrid',choices=['true','false'],default='false',help='基准使用原版连续积分；混杂事件分支保留作诊断')
    ap.add_argument('--keep-open',action='store_true',help='完成记录后保持三维场景，Ctrl+C退出');args=ap.parse_args()
    spec=scenario_spec(args.scenario);workspace=Path('/root/rotortm_upstream_7c70274c');root=workspace/'src/RotorTM';config=root/'rotor_tm_config/config'
    os.environ.update(ROS_MASTER_URI='http://localhost:%d'%args.port,ROS_HOSTNAME='localhost')
    os.environ['DISABLE_ROS1_EOL_WARNINGS']='1'
    os.environ['PYTHONPATH']='/root/rotortm-venv/lib/python3.8/site-packages:'+os.environ.get('PYTHONPATH','')
    with socket.socket() as s:
        s.settimeout(.3)
        if s.connect_ex(('127.0.0.1',args.port))==0:raise RuntimeError('测试端口已占用，不干扰已有场景')
    paths={'payload':config/'load_params'/spec['payload'],'mechanism':config/'attach_mechanism/cable'/spec['mechanism'],'gains':config/'control_params'/spec['gains']}
    uav_dir=config/'uav_params';control_dir=config/'control_params';profile=None
    mission={'半径_米':1.,'周期_秒':10.,'终点保持_秒':5.}
    if args.profile:
        profile,external_paths,external_dir=load_external_profile(args.profile)
        if profile.get('允许启动') is False:raise ValueError(profile.get('否决原因','该资料配置已否决，禁止作为当前工程配置运行'))
        spec=profile['构型'];paths=external_paths
        uav_dir=external_dir;control_dir=external_dir;mission=profile['任务']
    radius=float(mission['半径_米']);period=float(mission['周期_秒']);hold=float(mission['终点保持_秒'])
    if not np.isfinite([radius,period,hold]).all() or radius<=0 or period<=4 or hold<0:raise ValueError('圆周参数不可行：周期须大于原版加减速等效时间4秒')
    cruise=2*period-8.;duration=16+cruise+hold
    transport=None;mission_config=None;reference_worker=None
    if args.mission:
        from transport_mission import TransportMission
        mission_config=json.loads(args.mission.read_text(encoding='utf-8'))
        if mission_config.get('类型') == '八字':
            from figure_eight import FigureEightMission
            transport=FigureEightMission(mission_config['X幅值_米'],mission_config['Y幅值_米'],mission_config['请求峰值速度_米每秒'],mission_config['加速度限制_米每二次方秒'],mission_config['jerk限制_米每三次方秒'],mission_config['完整八字圈数'],mission_config['终点保持_秒'])
        else:
            transport=TransportMission(mission_config['单边距离_米'],mission_config['拐角尺度_米'],mission_config['请求峰值速度_米每秒'],mission_config['加速度限制_米每二次方秒'],mission_config['终点保持_秒'])
        duration=transport.duration
    payload=yaml.safe_load(paths['payload'].read_text());mechanism=yaml.safe_load(paths['mechanism'].read_text())
    uav_parameters={name:yaml.safe_load((uav_dir/(name+'.yaml')).read_text()) for name in mechanism['robot_list']}
    names=[];counts={}
    for model in mechanism['robot_list']:
        name=uav_parameters[model]['uav_name'];counts[name]=counts.get(name,0)+1;names.append(name+str(counts[name]))
    if payload.get('inertia'):validate_inertia(payload['inertia'])
    physics=root/'rotor_tm_sim/src/rotor_tm_sim/simulation_base.py';before=hashlib.sha256(physics.read_bytes()).hexdigest()
    assert before==hashlib.sha256((SOURCE/'rotor_tm_sim/src/rotor_tm_sim/simulation_base.py').read_bytes()).hexdigest()
    audited={}
    for rel in ['rotor_tm_sim/src/rotor_tm_sim/simulation_base.py','rotor_tm_control/src/rotor_tm_control/controller.py','rotor_tm_traj/src/rotor_tm_traj/traj.py']:
        runtime=root/rel;original=SOURCE/rel
        if not runtime.exists():continue
        digest=hashlib.sha256(runtime.read_bytes()).hexdigest()
        if digest!=hashlib.sha256(original.read_bytes()).hexdigest():raise RuntimeError('原版源码校验不一致：'+rel)
        audited[rel]=digest
    out=new_run_directory(BASE.parent/'数据','运输速度验证' if transport else ('资料驱动三机运输' if profile else '文献模型基线'));out.mkdir(parents=True,exist_ok=True)
    if clock_session is not None:clock_session.attach(out/'时钟环境记录.json')
    launch=ET.Element('launch');ET.SubElement(launch,'param',name='/hybrid_switch',value=args.hybrid)
    ET.SubElement(launch,'param',name='/use_sim_time',value='false')
    arguments=' '.join(map(str,[paths['payload'],str(uav_dir)+'/',paths['mechanism'],paths['gains'],str(control_dir)+'/']))
    ET.SubElement(launch,'node',pkg='rotor_tm',type='runsim.py',name='sim',output='screen',args=arguments)
    if not transport:ET.SubElement(launch,'node',pkg='rotor_tm_traj',type='traj_node.py',name='traj',output='screen')
    for i in range(spec['n']):ET.SubElement(launch,'node',pkg='rotor_tm_control',type='controller_node.py',name='controller_%d'%(i+1),output='screen',args='%d 0 %s'%(i,arguments))
    if args.visual:
        # Display-only copy: the upstream window size was saved on a 4K monitor.
        view=yaml.safe_load((root/'rotor_tm_sim/launch/rviz_config_ukf_vio.rviz').read_text())
        if transport:
            from transport_view import follow_actual_payload
            view=follow_actual_payload(view)
        view['Window Geometry'].update(Width=1100,Height=760,X=60,Y=60)
        view['Window Geometry'].pop('QMainWindow State',None)
        view_path=out/'本次显示配置.rviz';view_path.write_text(yaml.safe_dump(view),encoding='utf-8')
        ET.SubElement(launch,'node',pkg='rviz',type='rviz',name='rviz',args='-d "'+str(view_path)+'"',output='screen')
    path=out/'文献基线.launch';ET.ElementTree(launch).write(path,encoding='utf-8',xml_declaration=True)
    config_record={'构型':spec,'时钟模式':'原版系统时钟；外部WSL环境只保留宿主时间源，无Rate替换或clock注入','原版混杂动力学开关':args.hybrid,'上游提交':COMMIT,'模型源码SHA256':before,'关键源码校验':audited,'参数来源':'固定上游YAML，不是应急物品实测参数',
        '任务来源':'RotorTM论文Fig.9：r=1m、周期10s；两圈返回和保持5秒为本项目验证要求',
        '起始条件':'原版初始悬停，不包含地面起飞或落地','上游执行器局限':'推力力矩直接进入方程；名义最大推力用于事后评估，不代表原版实施旋翼饱和',
        '坐标与测量':'原版默认无额外噪声的仿真状态输出，非实测；载荷姿态仅对刚体有物理意义',
        '控制方法':'RotorTM配套cooperative_suspended_payload_controller：载荷位置PD+加速度前馈、SO(3)姿态误差、伪逆受力分配、绳向与单机姿态控制；不是NMPC或约束QP',
        '无人机参数':uav_parameters,
        '任务参数':{'半径_米':1.,'匀速周期_秒':10.,'匀速参考速度_米每秒':2*np.pi/10.,'加减速各_秒':8.,'匀速段_秒':12.,'总参考转数':2.,'终点保持_秒':5.,'速度性质':'文献基准，非真实应急任务需求速度'},
        '参数':{k:yaml.safe_load(p.read_text()) for k,p in paths.items()}}
    config_record['无人机话题名称']=names
    config_record['任务参数']={'半径_米':radius,'匀速周期_秒':period,'匀速参考速度_米每秒':2*np.pi*radius/period,'加减速各_秒':8.,'匀速段_秒':cruise,'总参考转数':2.,'终点保持_秒':hold}
    if profile:
        config_record['参数来源']='资料驱动外部配置；厂家数据、开源代理参数和工程估计分别列在资料应用，不是全套实测'
        config_record['任务来源']='资料驱动配置中的局部转运研究任务，低速起步；不是厂商速度认证或现场需求测量'
        config_record['资料应用']=profile['资料应用']
    if transport:
        config_record['任务参数']=transport.summary()
        config_record['任务配置']=mission_config
        config_record['任务来源']='项目研究工况；不是厂商速度承诺或已核定现场任务'
        config_record['参考源']=transport.summary()['方法']+'；原版物理模型与控制器不变'
        config_record['等待手动开始']=args.wait_for_start
    if clock_session is not None:
        config_record['时钟环境']=dict(clock_session.record)
        if not clock_session.record['已启用']:config_record['时钟模式']='原版系统时钟；本次未启用WSL时间源管理（诊断或非WSL）'
    (out/'初始参数与来源.json').write_text(json.dumps(config_record,ensure_ascii=False,indent=2),encoding='utf-8')
    (out/'实验说明.md').write_text('# 本次原版三机/多机运输实验\n\n场景：'+spec['label']+'\n\n直接运行固定上游模型和配套控制器；无外部时钟替换。原版hybrid_switch='+args.hybrid+'。\n\n任务：半径%g米、匀速周期%g秒，含原版加减速的两圈参考，终点保持%g秒。'%(radius,period,hold)+'从空中悬停开始，无地面起飞。完整参数与资料应用见初始参数与来源.json。\n\n数据与图像由模型运行状态及原版ROS输出生成，未写死结果。推力和力矩为指令，几何摆角不等于拉力或松绳时的真实绳形。失败与记录间隔异常保留，不作为可靠性能结果。',encoding='utf-8')
    if transport:
        (out/'实验说明.md').write_text('# 本次三机运输速度验证\n\n直线—平滑转弯—直线—保持；空中悬停开始，无地面起降。\n\n任务设定与实际参考峰值见初始参数与来源.json，实际运动由原版模型与控制器计算。位置、速度、加速度参考来自分段五次Hermite插值，非最小snap优化。加速度限制可能使实际参考峰值低于请求值，不能将该次视为已验证请求速度。\n\n未引入执行器饱和、电机动态或高速载荷气动的完整验证；即使轨迹误差小也不是实机高速认证。原始状态、控制指令、消息年龄与时钟异常全部保留。',encoding='utf-8')
        if mission_config.get('类型') == '八字':
            (out/'实验说明.md').write_text('# 三机八字运输实验\n\n启动后保持初始空中悬停，手动开始后绕行完整八字并返回起点保持；不含地面起飞。\n\n'+json.dumps(transport.summary(),ensure_ascii=False,indent=2)+'\n\n只生成参考；实际轨迹、姿态、受力由原版RotorTM计算。参考限制不等于实际状态限制，尚非实机可靠性认证。',encoding='utf-8')
    state={'payload':None,'reference':None,'uavs':{},'commands':{}};rows=[];process=None;failure=None;start_gate=None
    bag=None;bag_thread=None;bag_temp=None;bag_queue=queue.Queue(maxsize=10000);dropped=[0];accepting=[True];bag_errors=[]
    header=['任务时间_秒']+['载荷实际%s_米'%a for a in 'XYZ']+['载荷参考%s_米'%a for a in 'XYZ']+['载荷倾角_度']
    header+=['载荷四元数%s_无量纲'%a for a in ['qw','qx','qy','qz']]
    header+=['载荷实际速度%s_米每秒'%a for a in 'XYZ']+['载荷参考速度%s_米每秒'%a for a in 'XYZ']
    for i in range(1,spec['n']+1):
        header+=['无人机%d位置%s_米'%(i,a) for a in 'XYZ']+['无人机%d速度%s_米每秒'%(i,a) for a in 'XYZ']
        header+=['无人机%d四元数%s_无量纲'%(i,a) for a in ['qw','qx','qy','qz']]+['无人机%d角速度%s_弧度每秒'%(i,a) for a in 'XYZ']
        header+=['无人机%d推力指令_牛'%i]+['无人机%d力矩指令%s_牛米'%(i,a) for a in 'XYZ']+['无人机%d消息年龄_秒'%i]
    try:
        with (out/'运行日志.txt').open('w') as log:
            process=subprocess.Popen(['roslaunch','-p',str(args.port),str(path)],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            import rospy
            from nav_msgs.msg import Odometry
            from rotor_tm_msgs.msg import FMCommand,PositionCommand
            from rotor_tm_traj.srv import Circle
            from visualization_msgs.msg import MarkerArray
            import rosbag
            from std_srvs.srv import Empty
            # Poll master before initializing the external recorder.
            import xmlrpc.client
            for _ in range(150):
                try:xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']).getPid('/literature_audit');break
                except ConnectionRefusedError:time.sleep(.2)
            rospy.init_node('literature_data_recorder',anonymous=True,disable_signals=True)
            fd,bag_temp=tempfile.mkstemp(prefix='rotortm_topics_',suffix='.bag');os.close(fd)
            bag=rosbag.Bag(bag_temp,'w')
            def write_messages():
                while True:
                    item=bag_queue.get()
                    try:
                        if item is None:return
                        bag.write(*item)
                    except Exception as exc:bag_errors.append(str(exc))
                    finally:bag_queue.task_done()
            bag_thread=threading.Thread(target=write_messages,daemon=True);bag_thread.start()
            def capture(topic,msg):
                if accepting[0]:
                    try:bag_queue.put_nowait((topic,msg,rospy.get_rostime()))
                    except queue.Full:dropped[0]+=1
            camera=None;last_camera_stamp=[None]
            if args.visual and transport:
                import tf2_ros
                from geometry_msgs.msg import TransformStamped
                camera=tf2_ros.TransformBroadcaster()
            def payload_cb(msg):
                state['payload']=msg;capture('/payload/odom',msg)
                if camera is not None and msg.header.stamp!=last_camera_stamp[0]:
                    last_camera_stamp[0]=msg.header.stamp
                    transform=TransformStamped();transform.header.stamp=msg.header.stamp
                    transform.header.frame_id=msg.header.frame_id;transform.child_frame_id='transport_camera'
                    pos=msg.pose.pose.position
                    transform.transform.translation.x=pos.x;transform.transform.translation.y=pos.y;transform.transform.translation.z=pos.z
                    transform.transform.rotation.w=1.
                    camera.sendTransform(transform)

            def ref_cb(msg):state['reference']=msg;capture('/payload/des_traj',msg)
            def uav_cb(msg,i):state['uavs'][i]=msg;capture('/'+names[i-1]+'/odom',msg)
            def cmd_cb(msg,i):state['commands'][i]=msg;capture('/controller_%d/'%i+names[i-1]+'/fm_cmd',msg)
            subscribers=[rospy.Subscriber('/payload/odom',Odometry,payload_cb,queue_size=1),rospy.Subscriber('/payload/des_traj',PositionCommand,ref_cb,queue_size=1)]
            marker_display=rospy.Publisher('/transport/markers',MarkerArray,queue_size=1) if args.visual and transport else None
            payload_triangles=None
            if marker_display is not None and payload.get('mesh_path')=='package://rotor_tm/mesh/triangular_payload.STL':
                from engineering_profile import stl_triangles
                from geometry_msgs.msg import Point
                triangles=stl_triangles(SOURCE/'rotor_tm_sim/mesh/triangular_payload.STL')
                # Same upstream surface, both winding directions for display;
                # avoids Ogre material/mesh-loader dependence. No geometry inflation.
                payload_triangles=[Point(*map(float,p)) for p in np.concatenate([triangles,triangles[:,::-1,:]]).reshape(-1,3)]
            def marker_cb(msg):
                capture('/system/marker',msg)
                if marker_display is not None:
                    from transport_view import highlight_payload
                    visible=highlight_payload(msg,spec['n']+2)
                    if payload_triangles is not None:
                        for marker in visible.markers:
                            if marker.id==spec['n']+2:
                                marker.type=11
                                marker.points=payload_triangles
                                marker.colors=[marker.color]*len(payload_triangles)
                                marker.mesh_resource=''
                    marker_display.publish(visible)
            subscribers.append(rospy.Subscriber('/system/marker',MarkerArray,marker_cb,queue_size=1))
            for i in range(1,spec['n']+1):
                subscribers+=[rospy.Subscriber('/'+names[i-1]+'/odom',Odometry,uav_cb,i,queue_size=1),rospy.Subscriber('/controller_%d/'%i+names[i-1]+'/fm_cmd',FMCommand,cmd_cb,i,queue_size=1)]
                subscribers.append(rospy.Subscriber('/'+names[i-1]+'/attach',Odometry,lambda msg,i=i:capture('/'+names[i-1]+'/attach',msg),queue_size=1))
            if not transport:rospy.wait_for_service('/traj_generator/Circle',timeout=35)
            deadline=time.monotonic()+30
            while state['payload'] is None or len(state['uavs'])<spec['n']:
                if time.monotonic()>deadline:raise RuntimeError('缺少初始状态，未运行')
                time.sleep(.05)
            if transport:
                from transport_mission import publish_reference
                pos=state['payload'].pose.pose.position
                origin=np.array([pos.x,pos.y,pos.z])
                if args.wait_for_start:
                    from figure_eight import HoldReference,StartGate
                    from std_srvs.srv import Trigger,TriggerResponse
                    start_gate=StartGate()
                    reference_worker=publish_reference(HoldReference(),origin,rospy.get_time())
                    def begin_transport(request):
                        success,message=start_gate.request()
                        return TriggerResponse(success=success,message=message)
                    start_service=rospy.Service('/transport/start',Trigger,begin_transport)
                    print('场景已启动并保持悬停；请点击“8字绕行.cmd”开始。',flush=True)
                    while not start_gate.event.wait(.1):
                        if process.poll() is not None:raise RuntimeError('等待开始时ROS节点退出')
                        if rospy.is_shutdown():raise RuntimeError('等待开始时ROS关闭')
                    reference_worker[0].set();reference_worker[1].join(timeout=2)
                start=rospy.get_time()
                config_record['参考原点_米']=origin.tolist()
                (out/'初始参数与来源.json').write_text(json.dumps(config_record,ensure_ascii=False,indent=2),encoding='utf-8')
                reference_worker=publish_reference(transport,origin,start)
            else:
                circle=rospy.ServiceProxy('/traj_generator/Circle',Circle)
                for attempt in range(30):
                    try:response=circle(radius,period,cruise);break
                    except rospy.ServiceException as exc:
                        if 'curr_state' not in str(exc) or attempt==29:raise
                        time.sleep(.1)
                if not response.success:raise RuntimeError(response.message)
                start=rospy.get_time()
            deadline=time.monotonic()+max(180,duration*3);last=-1
            previous_elapsed=0.
            last_stamp=None;last_advance=time.monotonic()
            while time.monotonic()<deadline:
                elapsed=rospy.get_time()-start
                if elapsed<previous_elapsed-.001:raise RuntimeError('ROS运行时钟回退：%.6f -> %.6f秒；本次拒绝作为有效验证，不修改原版时钟或动力学'%(previous_elapsed,elapsed))
                previous_elapsed=elapsed
                if elapsed>duration:break
                p=state['payload'];d=state['reference']
                stamp=p.header.stamp.to_sec()
                if last_stamp is None or stamp>last_stamp:last_stamp=stamp;last_advance=time.monotonic()
                if time.monotonic()-last_advance>2:raise RuntimeError('载荷状态时间超过2秒未前进，停止记录，不能作为有效运输结果')
                if p is not None and d is not None and len(state['commands'])==spec['n']:
                    q=p.pose.pose.orientation;pos=p.pose.pose.position;des=d.position
                    tilt=float(np.degrees(np.arccos(np.clip(1-2*(q.x*q.x+q.y*q.y),-1,1))))
                    row=[p.header.stamp.to_sec()-start,pos.x,pos.y,pos.z,des.x,des.y,des.z,tilt]
                    row += [q.w,q.x,q.y,q.z]
                    velocity=p.twist.twist.linear
                    row += [velocity.x,velocity.y,velocity.z,d.velocity.x,d.velocity.y,d.velocity.z]
                    for i in range(1,spec['n']+1):
                        u=state['uavs'][i];pos=u.pose.pose.position;v=u.twist.twist.linear;q=u.pose.pose.orientation;w=u.twist.twist.angular;cmd=state['commands'][i]
                        row += [pos.x,pos.y,pos.z,v.x,v.y,v.z,q.w,q.x,q.y,q.z,w.x,w.y,w.z,cmd.thrust,cmd.moments.x,cmd.moments.y,cmd.moments.z,p.header.stamp.to_sec()-u.header.stamp.to_sec()]
                    if not rows or row[0]>rows[-1][0]:rows.append(row)
                if int(elapsed)//5!=last:print(spec['label'],round(elapsed,1),len(rows),flush=True);last=int(elapsed)//5
                if process.poll() is not None:raise RuntimeError('ROS节点提前退出')
                time.sleep(.05)
    except KeyboardInterrupt:
        if not rows or rows[-1][0]<duration-.5:failure='运行被中断，记录未完成'
    except Exception as exc:failure=str(exc)
    finally:
        if start_gate is not None:start_gate.finish()
        if reference_worker is not None and (failure or not args.keep_open):
            reference_worker[0].set();reference_worker[1].join(timeout=2)
        accepting[0]=False
        if bag_thread is not None:bag_queue.put(None);bag_queue.join();bag_thread.join()
        if bag is not None:
            bag.close();shutil.copyfile(bag_temp,str(out/'RotorTM原始话题.bag'));os.unlink(bag_temp);bag=None
        def stop_owned_process():
            if process is None:return
            try:os.killpg(process.pid,signal.SIGINT);process.wait(timeout=12)
            except (ProcessLookupError,subprocess.TimeoutExpired):
                try:os.killpg(process.pid,signal.SIGTERM)
                except ProcessLookupError:pass
        if failure or not args.keep_open:stop_owned_process()
        with (out/'中文采样数据.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.writer(f);w.writerow(header);w.writerows(rows)
        unchanged=hashlib.sha256(physics.read_bytes()).hexdigest()==before
        result={'场景':spec['label'],'记录样本':len(rows),'异常':failure,'原版模型未修改':unchanged,'是否完成预定观察':bool(rows and rows[-1][0]>=duration-.5 and failure is None),
            '原始话题队列溢出丢弃数':dropped[0],'原始话题写入错误':bag_errors,
            '比较限制':'不同场景载荷与机数不同，不能用误差直接排名机数优劣；不包含地面起飞、执行器饱和或实际产品性能验证'}
        if rows:
            a=np.array(rows);err=np.linalg.norm(a[:,1:4]-a[:,4:7],axis=1)
            result.update(采样位置均方根误差_米=float(np.sqrt(np.mean(err**2))),最大位置误差_米=float(err.max()))
        (out/'结果摘要.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
        try:
            from upstream_analysis import analyze
            analysis=analyze(out)
            result['记录质量']=analysis['记录质量']
            (out/'结果摘要.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
        except Exception as exc:(out/'图片生成失败.txt').write_text(str(exc),encoding='utf-8')
        if transport:
            from speed_experiments import write_run_summary
            write_run_summary(out)
        print(out,json.dumps(result,ensure_ascii=False),flush=True)
        if args.keep_open and failure is None:
            print('数据与图像已保存；场景保持。按Ctrl+C结束本次仿真，再运行入口可重新开始。',flush=True)
            try:
                while process.poll() is None:time.sleep(.2)
            except KeyboardInterrupt:pass
            finally:
                if reference_worker is not None:reference_worker[0].set();reference_worker[1].join(timeout=2)
                stop_owned_process()
        if failure:raise RuntimeError(failure)


if __name__=='__main__':
    import sys
    from wsl_clock_session import WslClockSession,interruption_handler
    signal.signal(signal.SIGTERM,interruption_handler)
    if hasattr(signal,"SIGHUP"):signal.signal(signal.SIGHUP,interruption_handler)
    if '-h' in sys.argv or '--help' in sys.argv:main()
    else:
        with WslClockSession(enabled='--unmanaged-clock' not in sys.argv) as clock_session:
            main(clock_session)

