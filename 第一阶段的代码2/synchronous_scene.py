"""ROS/RViz bridge for original RotorTM EOM under one authoritative physics clock."""
import json,os,signal,socket,subprocess,tempfile,time,shutil,csv,hashlib,sys
from pathlib import Path
import numpy as np
from synchronous_transport import BASE,SOURCE,COMMIT,load_parameters,UpstreamPlant,ControlPolicy,csv_header,diagnostic_header
from figure_eight import FigureEightMission,HoldReference,StartGate
from data_paths import new_run_directory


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
    settings=json.loads((BASE/'参数设置/当前控制实验.json').read_text(encoding='utf-8'))
    kind=settings['任务类型'];name=settings['控制器'];condition=settings['非理想条件']
    if name not in ['geometric','integral','mpc','integral_filtered','composite_filtered','allocated_filtered','coupled_nmpc'] or condition not in ['ideal','mass_bias','local_imu_delay','sensor_delay']:raise ValueError('无效控制器或条件')
    dt=float(settings['物理积分步_秒']);substeps=int(round(.01/dt))
    if dt<=0 or substeps<1 or abs(substeps*dt-.01)>1e-12:raise ValueError('积分步须正且整除0.01秒')
    profile=BASE/'参数设置/论文参考三机科研平台_代理参数/profile.json'
    pp,pu=load_parameters(profile);cp,cu=load_parameters(profile)
    if condition=='mass_bias':pp.mass*=1.15;pp.I*=1.15;pp.invI=np.linalg.inv(pp.I)
    plant=UpstreamPlant(pp,pu);n=pp.nquad
    policy=ControlPolicy(name,cp,cu,condition in ['sensor_delay','local_imu_delay'],condition=='local_imu_delay')
    if kind=='八字':
        task=json.loads((BASE/'参数设置/运输任务/当前运输任务.json').read_text(encoding='utf-8'))
        mission=FigureEightMission(task['X幅值_米'],task['Y幅值_米'],task['请求峰值速度_米每秒'],task['加速度限制_米每二次方秒'],task['jerk限制_米每三次方秒'],task['完整八字圈数'],task['终点保持_秒'])
        obstacle_config=None
    elif kind=='已知障碍规划':
        from route_planning import WaypointMission
        obstacle_config=json.loads((BASE/'参数设置/运输任务/已知障碍规划任务.json').read_text(encoding='utf-8'))
        mission=WaypointMission(obstacle_config['路线']['路径点_米'])
    else:raise ValueError('未识别任务类型')
    out=None;bag=None;rows=[];feedback_rows=[];diagnostics=[];allocation_rows=[];core=None;rviz=None;started_at=None;failure=None;done=False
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
        pathpub=rospy.Publisher('/payload/path',RosPath,queue_size=1)
        tf=tf2_ros.TransformBroadcaster()
        def begin(req):
            success,message=gate.request()
            return TriggerResponse(success=success,message=message)
        service=rospy.Service('/transport/start',Trigger,begin)
        view=yaml.safe_load((SOURCE/'rotor_tm_sim/launch/rviz_config_ukf_vio.rviz').read_text())
        view=follow_actual_payload(view);view['Window Geometry'].update(Width=1100,Height=760,X=60,Y=60)
        view['Window Geometry'].pop('QMainWindow State',None)
        fd,viewname=tempfile.mkstemp(suffix='.rviz');os.close(fd)
        Path(viewname).write_text(yaml.safe_dump(view),encoding='utf-8')
        rviz=subprocess.Popen(['rviz','-d',viewname],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,start_new_session=True)
        triangles=stl_triangles(SOURCE/'rotor_tm_sim/mesh/triangular_payload.STL')
        points=[Point(*map(float,p)) for p in np.concatenate([triangles,triangles[:,::-1,:]]).reshape(-1,3)]
        actual_path=RosPath();actual_path.header.frame_id='simulator'
        limits=np.array([u.maxF for u in pu]);last_print=0
        print('同步场景已启动，只保持悬停；点击8字绕行.cmd开始。控制器：'+name+'，条件：'+condition,flush=True)
        while not rospy.is_shutdown():
            wall_start=time.monotonic()
            stamp=rospy.Time.from_sec(1.+clock)
            clocks.publish(Clock(clock=stamp))
            if gate.event.is_set() and started_at is None:
                started_at=clock
                out=new_run_directory(BASE.parent/'数据','同步交互运输')
                if policy.nmpc is not None:
                    from nmpc_policy import write_records
                    warm=out/'任务前NMPC等待记录';warm.mkdir()
                    write_records(warm,policy)
                    (warm/'说明.md').write_text('任务尚未开始，任务时间固定为0；本目录仅记录初始化/悬停求解，不计入运输统计。',encoding='utf-8')
                    policy.nmpc_records=[];policy.nmpc_plans=[];policy.nmpc_tracking=[]
                    policy.nmpc_force_update=True
                config={'构型':{'n':n},'控制实验设置':settings,'任务':mission.summary(),'模型':'直接调用RotorTM原始EOM；统一物理时间与/clock，外部RK4，不修改原方程',
                    '真实载荷质量_千克':pp.mass,'控制器估计载荷质量_千克':cp.mass,'上游提交':COMMIT,
                    '上游模型SHA256':hashlib.sha256((SOURCE/'rotor_tm_sim/src/rotor_tm_sim/simulation_base.py').read_bytes()).hexdigest(),
                    '参数':{'mechanism':yaml.safe_load((profile.parent/'mechanism.yaml').read_text()),'payload':yaml.safe_load((profile.parent/'payload.yaml').read_text())},
                    '无人机参数':{u.uav_name:yaml.safe_load((profile.parent/(u.uav_name+'.yaml')).read_text()) for u in pu},
                    '总推力已裁剪':True,'边界':'无单桨混控；无碰撞动力学、松绳切换或真实风场；物理时间不是运行耗时，误差真实记录'}
                config.update(起始真实状态=plant.state.tolist(),等待物理时间_秒=clock,
                              积分器起始状态=policy.integral.value.tolist(),实验器SHA256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
                config['配置文件快照']={f.name:yaml.safe_load(f.read_text(encoding='utf-8')) for f in sorted(profile.parent.glob('*.yaml'))}
                config['积分是否实际启用']=name in ['integral','integral_filtered','composite_filtered','allocated_filtered']
                config['NMPC设置']=policy.nmpc.configuration() if policy.nmpc else None
                config['约束分配设置']=dict(cone_degrees=policy.allocator.cone_degrees,min_vertical=policy.allocator.min_vertical,budget_ratio=policy.allocator.budget_ratio) if policy.allocator else None
                config['外部控制源码SHA256']={name:hashlib.sha256((BASE/name).read_bytes()).hexdigest() for name in ['synchronous_transport.py','allocated_geometric.py','constrained_allocation.py','control_candidates.py','coupled_prediction.py','coupled_nmpc.py','nmpc_policy.py']}
                config['控制器源码SHA256']=hashlib.sha256((BASE/'control_candidates.py').read_bytes()).hexdigest()
                config['控制候选参数']=dict(Ki=policy.integral.gain,补偿上限_米每二次方秒=policy.integral.limit,
                                               复合系数_每秒=getattr(policy.integral,'c',None))
                (out/'初始参数与来源.json').write_text(json.dumps(config,ensure_ascii=False,indent=2),encoding='utf-8')
                fd,bag_path=tempfile.mkstemp(suffix='.bag');os.close(fd);bag=rosbag.Bag(bag_path,'w')
                print('开始当前运输任务；数据目录：'+str(out),flush=True)
            t=0. if started_at is None else clock-started_at
            active=HoldReference() if started_at is None else mission
            x=plant.state.copy();ref=active.sample(t);measured=x.copy()
            if condition in ['sensor_delay','local_imu_delay']:
                for k in range(n+1):
                    measured[13*k:13*k+3]+=rng.normal(0,.005,3);measured[13*k+3:13*k+6]+=rng.normal(0,.02,3)
            history.append(measured)
            if len(history)>6:history.pop(0)
            feedback=history[max(0,len(history)-5)].copy() if condition in ['sensor_delay','local_imu_delay'] else measured
            if condition=='local_imu_delay':
                for k in range(1,n+1):feedback[13*k+6:13*k+13]=measured[13*k+6:13*k+13]
            forces,moments=policy.command(feedback,active,t,step)
            raw_forces=forces.copy();forces=np.clip(forces,0,limits)
            policy.previous_saturation=bool(np.any(abs(forces-raw_forces)>1e-10))
            plant.model.uav_F=forces;plant.model.uav_M=moments.T
            if step%5==0:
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
                        m.type=10;m.mesh_resource='package://rotor_tm/mesh/uav/hummingbird.mesh';m.scale.x=m.scale.y=m.scale.z=.5;m.color.b=1.
                    markers.markers.append(m)
                R=utilslib.QuatToRot(x[6:10]);cables=Marker();cables.header.frame_id='simulator';cables.header.stamp=stamp;cables.id=n+2;cables.type=5
                cables.pose.orientation.w=1.;cables.scale.x=.008;cables.color.r=cables.color.g=cables.color.b=.35;cables.color.a=1.
                for i in range(n):cables.points.extend([Point(*map(float,x[:3]+R@pp.rho_vec_list[:,i])),Point(*map(float,x[13*(i+1):13*(i+1)+3]))])
                markers.markers.append(cables)
                if obstacle_config:
                    for i,(ox,oy,r) in enumerate(obstacle_config['障碍_中心XY及半径_米']):
                        m=Marker();m.header.frame_id='simulator';m.header.stamp=stamp;m.id=100+i;m.type=3;m.pose.orientation.w=1.;m.pose.position.x=ox;m.pose.position.y=oy
                        m.scale.x=m.scale.y=2*r;m.scale.z=3.;m.color.r=.5;m.color.a=.5;markers.markers.append(m)
                publish('/transport/markers',markerpub,markers)
                trans=TransformStamped();trans.header.stamp=stamp;trans.header.frame_id='simulator';trans.child_frame_id='transport_camera'
                trans.transform.translation.x,trans.transform.translation.y,trans.transform.translation.z=map(float,x[:3]);trans.transform.rotation.w=1.;tf.sendTransform(trans)
                if started_at is not None and not done:
                    q=x[6:10];tilt=np.degrees(np.arccos(np.clip(1-2*(q[1]**2+q[2]**2),-1,1)))
                    row=[t,*x[:3],*ref[0],tilt,*q,*x[3:6],*ref[1]]
                    for i in range(n):row.extend([*x[13*(i+1):13*(i+2)],forces[i],*moments[i],.04 if condition in ['sensor_delay','local_imu_delay'] else 0.])
                    rows.append(row);feedback_rows.append([t,*x[:6],*feedback[:6],*policy.last_feedback[:6]])
                    diagnostics.append(policy.diagnostic_row(t,x,pp,raw_forces,forces))
                    if policy.last_allocation is not None:
                        from allocated_geometric import allocation_row
                        allocation_rows.append(allocation_row(t,policy.last_allocation,raw_forces,forces,limits))
                    pose=PoseStamped();pose.header=desired.header;pose.header.frame_id='simulator'
                    pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=map(float,x[:3]);pose.pose.orientation.w=1.
                    actual_path.header.stamp=stamp;actual_path.poses.append(pose);pathpub.publish(actual_path)
                if started_at is not None and t>=mission.duration and not done:
                    done=True;gate.finish();bag.close();bag=None;shutil.copyfile(bag_path,str(out/'RotorTM原始话题.bag'));os.unlink(bag_path)
                    save(out,rows,feedback_rows,n,None,diagnostics,allocation_rows,policy)
                    print('任务结束，已保存真实数据与图片。场景保持；重新实验请Ctrl+C退出再启动。',flush=True)
            if not np.isfinite(x).all():raise RuntimeError('物理状态非有限，停止并保留失败记录')
            if started_at is not None and int(t)//10>last_print:print('物理任务时间',round(t,2),flush=True);last_print=int(t)//10
            for sub in range(substeps):plant.step(clock+sub*dt,dt)
            clock+=.01;step+=1
            time.sleep(max(0,.01-(time.monotonic()-wall_start)))
    except KeyboardInterrupt:pass
    except Exception as exc:failure=repr(exc);raise
    finally:
        if bag is not None:
            bag.close()
            if out is not None:shutil.copyfile(bag_path,str(out/'RotorTM原始话题.bag'))
            os.unlink(bag_path)
        if out is not None and not done:save(out,rows,feedback_rows,n,failure or '中途结束，未完成任务',diagnostics,allocation_rows,policy)
        for process in [rviz,core]:
            if process is not None:
                try:os.killpg(process.pid,signal.SIGINT);process.wait(timeout=8)
                except (ProcessLookupError,subprocess.TimeoutExpired):
                    try:os.killpg(process.pid,signal.SIGTERM)
                    except ProcessLookupError:pass
        if 'viewname' in locals():
            try:os.unlink(viewname)
            except FileNotFoundError:pass


def save(out,rows,feedback,n,failure,diagnostics=None,allocation=None,policy=None):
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
    (out/'结果摘要.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    (out/'实验说明.md').write_text('# 同步交互运输\n\n'+json.dumps(result,ensure_ascii=False,indent=2)+'\n\n仅张紧绳分支；真实状态由原版EOM计算，未设置到参考上。总推力裁剪不是完整单桨混控。路径地图为研究假设，尚无全几何碰撞动力学。',encoding='utf-8')
    if rows:
        from upstream_analysis import analyze
        try:analyze(out)
        except Exception as exc:(out/'图片生成失败.txt').write_text(repr(exc),encoding='utf-8')


if __name__=='__main__':
    def stop(signum,frame):raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGHUP,stop)
    if '--headless' in sys.argv:
        from synchronous_transport import run
        from types import SimpleNamespace
        s=json.loads((BASE/'参数设置/当前控制实验.json').read_text(encoding='utf-8'))
        task=json.loads((BASE/'参数设置/运输任务/当前运输任务.json').read_text(encoding='utf-8'))
        out,result=run(SimpleNamespace(controller=s['控制器'],condition=s['非理想条件'],seed=s['随机种子'],dt=s['物理积分步_秒'],laps=task['完整八字圈数'],mission='planned' if s['任务类型']=='已知障碍规划' else 'eight'))
        raise SystemExit(1 if result.get('异常') else 0)
    else:main()
