"""Synchronous harness calling untouched RotorTM EOM and geometric control.

No ROS wall-clock integration. No state is assigned to the requested trajectory.
This harness covers only the continuously taut branch, not hybrid rope events.
"""
import argparse,copy,csv,hashlib,json,os,time,sys
from pathlib import Path
for key in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS']:os.environ[key]='1'
import numpy as np
from literature_basis import BASE,SOURCE,COMMIT
for package in ['rotor_tm_control','rotor_tm_sim','rotor_tm_utils']:
    sys.path.insert(0,str(SOURCE/package/'src'/package))
from figure_eight import FigureEightMission
from control_candidates import PreviewMPC,IntegralCorrection,CompositeIntegral,DelayedStateFilter,historical_time_audit
from data_paths import new_run_directory


def load_parameters(profile):
    from rotor_tm_utils.read_params import read_params
    profile=Path(profile);spec=json.loads(profile.read_text(encoding='utf-8'))
    root=profile.parent
    return read_params().system_setup(str(root/spec['文件']['payload']),str(root)+'/',str(root/spec['文件']['mechanism']),str(root/spec['文件']['gains']),str(root)+'/')


class UpstreamPlant:
    def __init__(self,p,u):
        from simulation_base import simulation_base
        from geometry_msgs.msg import Wrench
        self.model=simulation_base.__new__(simulation_base)
        m=self.model
        m.pl_params,m.uav_params=p,u
        m.nquad=p.nquad;m.pl_dim_num=m.uav_dim_num=13
        m.rho_vec_list=p.rho_vec_list;m.cable_len_list=np.asarray(p.cable_length)
        m.cable_is_slack=np.zeros(p.nquad);m.sim_start=False
        m.ext_force=np.zeros(3);m.ext_torque=np.zeros(3);m.wrench_value=Wrench()
        # Rounded upstream anchor coordinates are slightly asymmetric. Solve
        # vertical static force/moment balance rather than assuming equal shares.
        vertical_map=np.vstack([np.ones(p.nquad),p.rho_vec_list[1],-p.rho_vec_list[0]])
        shares=np.linalg.lstsq(vertical_map,np.array([p.mass*p.grav,0.,0.]),rcond=None)[0]
        if np.any(shares<=0):raise ValueError('初始竖直构型无法用正拉力平衡')
        m.uav_F=shares+np.array([q.mass*p.grav for q in u])
        m.uav_M=np.zeros((3,p.nquad))
        self.state=np.zeros(13*(1+p.nquad));self.state[6]=1.
        for i in range(p.nquad):
            self.state[13*(i+1):13*(i+1)+3]=p.rho_vec_list[:,i]+[0,0,p.cable_length[i]]
            self.state[13*(i+1)+6]=1.
        # Initialize derivative side variables through the original routine.
        m.hybrid_cooperative_rigidbody_pl_transportationEOM(0.,self.state)
    def derivative(self,t,x):
        return self.model.hybrid_cooperative_rigidbody_pl_transportationEOM(t,x)
    def step(self,t,dt):
        x=self.state
        k1=self.derivative(t,x)
        k2=self.derivative(t+dt/2,x+dt*k1/2)
        k3=self.derivative(t+dt/2,x+dt*k2/2)
        k4=self.derivative(t+dt,x+dt*k3)
        self.state=x+dt*(k1+2*k2+2*k3+k4)/6
        return self.state


def assemble_feedback(x,p,ref):
    from rotor_tm_utils import utilslib
    def body(s):
        return {k:s[a:b].reshape(-1,1).copy() for k,a,b in [('pos',0,3),('vel',3,6),('quat',6,10),('omega',10,13)]}
    pl=body(x[:13]);pl['rot']=utilslib.QuatToRot(pl['quat'])
    for key,value in zip(['pos_des','vel_des','acc_des','jrk_des'],ref):pl[key]=np.asarray(value).reshape(3,1)
    pl.update(quat_des=np.array([[1.],[0.],[0.],[0.]]),omega_des=np.zeros((3,1)),yaw_des=0.,yawdot_des=0.)
    qd={}
    for i in range(p.nquad):
        q=body(x[13*(i+1):13*(i+2)]);q['rot']=utilslib.QuatToRot(q['quat'])
        rho=p.rho_vec_list[:,i:i+1]
        delta=pl['pos']+pl['rot']@rho-q['pos']
        xi=delta/np.linalg.norm(delta)
        q.update(xi=xi,xixiT=xi@xi.T,
                 xidot=(pl['vel']+pl['rot']@np.cross(pl['omega'].ravel(),rho.ravel()).reshape(3,1)-q['vel'])/p.cable_length[i],
                 yaw_des=0.,yawdot_des=0.)
        qd[i]=q
    return pl,qd


def csv_header(n):
    h=['任务时间_秒']+['载荷实际%s_米'%a for a in 'XYZ']+['载荷参考%s_米'%a for a in 'XYZ']+['载荷倾角_度']
    h+=['载荷四元数%s_无量纲'%a for a in ['qw','qx','qy','qz']]
    h+=['载荷实际速度%s_米每秒'%a for a in 'XYZ']+['载荷参考速度%s_米每秒'%a for a in 'XYZ']
    for i in range(1,n+1):
        h+=['无人机%d位置%s_米'%(i,a) for a in 'XYZ']+['无人机%d速度%s_米每秒'%(i,a) for a in 'XYZ']
        h+=['无人机%d四元数%s_无量纲'%(i,a) for a in ['qw','qx','qy','qz']]+['无人机%d角速度%s_弧度每秒'%(i,a) for a in 'XYZ']
        h+=['无人机%d推力指令_牛'%i]+['无人机%d力矩指令%s_牛米'%(i,a) for a in 'XYZ']+['无人机%d消息年龄_秒'%i]
    return h


class ControlPolicy:
    def __init__(self,name,p,u,delayed=False,local_imu=False,allocation_settings=None,nmpc_solver=None):
        from rotor_tm_control.controller import controller
        self.name,self.p,self.u=name,p,u
        self.controllers=[controller() for _ in u]
        self.integral=CompositeIntegral() if name=='composite_filtered' else IntegralCorrection()
        self.mpc=PreviewMPC();self.last_acc=np.zeros(3);self.previous_saturation=False
        self.filter=DelayedStateFilter(local_imu=local_imu) if name in ['integral_filtered','composite_filtered','allocated_filtered','coupled_nmpc'] and delayed else None
        self.allocator=None;self.last_allocation=None
        if name=='allocated_filtered':
            from constrained_allocation import CableAllocator
            s=json.loads((BASE/'参数设置/约束分配设置.json').read_text(encoding='utf-8'))
            settings=dict(cone_degrees=s['虚拟方向锥半角_度'],min_vertical=s['虚拟绳力最小竖直分量_牛'],budget_ratio=s['名义推力预算比例'])
            settings.update(allocation_settings or {});self.allocator=CableAllocator(**settings)
        self.nmpc=None;self.nmpc_records=[];self.nmpc_plans=[];self.nmpc_tracking=[];self.nmpc_force_update=False
        if name=='coupled_nmpc':
            from coupled_nmpc import CoupledNMPC
            self.nmpc=nmpc_solver if nmpc_solver is not None else CoupledNMPC(p,u)
            self.nmpc.reset(p,u)
        self.cpu=[];self.last_feedback=None
    def command(self,feedback,mission,t,step):
        if self.filter is not None:feedback=self.filter.update(feedback)
        self.last_feedback=feedback.copy()
        p,u=self.p,self.u
        pl,qd=assemble_feedback(feedback,p,mission.sample(t))
        if self.name=='composite_filtered':
            pl['acc_des']+=self.integral.command((pl['pos_des']-pl['pos']).ravel(),(pl['vel_des']-pl['vel']).ravel(),.01,enabled=not self.previous_saturation).reshape(3,1)
        elif self.name in ['integral','integral_filtered','allocated_filtered']:
            pl['acc_des']+=self.integral.command(pl['pos_des'].ravel()-pl['pos'].ravel(),.01).reshape(3,1)
        elif self.name=='mpc':
            if step%10==0:
                preview=[mission.sample(t+(k+1)*self.mpc.dt) for k in range(self.mpc.N)]
                refs=np.array([np.r_[r[0],r[1]] for r in preview])
                self.last_acc=self.mpc.command(np.r_[pl['pos'].ravel(),pl['vel'].ravel()],refs,np.array([r[2] for r in preview]))
            pl['acc_des']=self.last_acc.reshape(3,1)-p.Kp@(pl['pos_des']-pl['pos'])-p.Kd@(pl['vel_des']-pl['vel'])
        tick=time.perf_counter();forces=[];moments=[];self.last_rotations=[]
        if self.nmpc is not None:
            from nmpc_policy import trajectory_commands
            if self.nmpc.last is None or self.nmpc_force_update or step%int(round(self.nmpc.dt/.01))==0:
                result=self.nmpc.command(feedback,mission,t)
                self.nmpc_plan_step=step;self.nmpc_force_update=False
                self.nmpc_records.append([t,result['seconds'],result['iterations'],result['violation'],result['objective'],float(result['tensions'].min()),float(np.max(np.linalg.norm(result['forces'],axis=1)/self.nmpc.limits)),*result['states'][:6,1],*result['forces'].ravel()])
                self.nmpc_plans.append((t,result['states'].copy(),result['inputs'].copy()))
            result=self.nmpc.last
            forces,moments,self.last_rotations,pref,vref,corrected=trajectory_commands(qd,self.controllers,u,self.nmpc,(step-self.nmpc_plan_step)*.01)
            if step%5==0 and t>=0:
                record=[t]
                for i in range(len(u)):record.extend([*pref[i],*vref[i],*corrected[i]])
                self.nmpc_tracking.append(record)
            self.last_mu=np.array([-result['tensions'][i]*result['states'][13+6*i:16+6*i,1] for i in range(len(u))])
        elif self.allocator is not None:
            from allocated_geometric import commands
            forces,moments,self.last_rotations,self.last_allocation=commands(pl,qd,p,u,self.controllers,self.allocator)
            self.last_mu=self.last_allocation['mu'].copy()
        else:
            for i,c in enumerate(self.controllers):
                mu,_,F,M,_,rotations=c.cooperative_suspended_payload_controller(pl,qd,p,u,i)
                self.last_rotations.append(rotations[i].copy())
                forces.append(float(np.asarray(F[i]).item()));moments.append(np.asarray(M[i]).reshape(3))
            self.last_mu=mu.reshape(len(u),3).copy()
        self.cpu.append(time.perf_counter()-tick)
        return np.asarray(forces),np.array(moments)

    def diagnostic_row(self,t,truth,plant_parameters,raw,applied):
        """Truth is used here for logging only, never passed into command()."""
        from rotor_tm_utils import utilslib
        from scipy.spatial.transform import Rotation
        from error_analysis import quaternion_angle
        R=utilslib.QuatToRot(truth[6:10]);row=[float(t),*self.integral.value]
        loss=[]
        for i,desired_R in enumerate(self.last_rotations):
            state=truth[13*(i+1):13*(i+2)];rho=plant_parameters.rho_vec_list[:,i]
            delta=truth[:3]+R@rho-state[:3];xi=delta/np.linalg.norm(delta)
            mu=self.last_mu[i];desired=-mu/np.linalg.norm(mu)
            qd=Rotation.from_matrix(desired_R).as_quat()[[3,0,1,2]]
            angle=float(quaternion_angle(state[6:10][None,:],qd[None,:])[0])
            rope=float(np.degrees(np.arccos(np.clip(xi@desired,-1,1))))
            row.extend([angle,rope,float(raw[i]-applied[i]),*qd,*desired])
            loss.append((np.outer(xi,xi)-np.eye(3))@mu)
        net=np.sum(loss,axis=0)
        moment=sum(np.cross(plant_parameters.rho_vec_list[:,i],R.T@loss[i]) for i in range(len(loss)))
        row.extend([float(np.linalg.norm(net)),float(np.linalg.norm(moment))])
        return row

def diagnostic_header(n):
    h=['任务时间_秒']+['积分补偿%s_米每二次方秒'%a for a in 'XYZ']
    for i in range(1,n+1):
        h+=['无人机%d姿态误差_度'%i,'无人机%d绳向误差_度'%i,'无人机%d推力裁剪差_牛'%i]
        h+=['无人机%d期望四元数%s'%(i,a) for a in ['qw','qx','qy','qz']]
        h+=['无人机%d期望绳向%s'%(i,a) for a in 'XYZ']
    return h+['虚拟合力投影缺口_牛','虚拟合力矩投影缺口_牛米']


def run(args):
    from rotor_tm_control.controller import controller
    import yaml
    profile=BASE/'参数设置/论文参考三机科研平台_代理参数/profile.json'
    pp,pu=load_parameters(profile);cp,cu=load_parameters(profile)
    if args.condition=='mass_bias':
        # Plant is heavier; controller keeps its nominal estimate. Uniform density scaling.
        pp.mass*=1.15;pp.I*=1.15;pp.invI=np.linalg.inv(pp.I)
    plant=UpstreamPlant(pp,pu)
    policy=ControlPolicy(args.controller,cp,cu,delayed=args.condition in ['sensor_delay','local_imu_delay'],local_imu=args.condition=='local_imu_delay',allocation_settings=getattr(args,'allocation_settings',None),nmpc_solver=getattr(args,'nmpc_solver',None))
    mpc=policy.mpc
    if getattr(args,'mission','eight')=='planned':
        from route_planning import WaypointMission
        route=json.loads((BASE/'参数设置/运输任务/已知障碍规划任务.json').read_text(encoding='utf-8'))
        mission=WaypointMission(route['路线']['路径点_米'])
    else:mission=FigureEightMission(laps=args.laps)
    dt=args.dt;control_dt=.01
    substeps=int(round(control_dt/dt))
    if abs(substeps*dt-control_dt)>1e-12:raise ValueError('积分步须整除0.01秒控制周期')
    out=new_run_directory(BASE.parent/'数据',getattr(args,'output_kind','控制算法对照'))
    sourcefiles={'物理模型':SOURCE/'rotor_tm_sim/src/rotor_tm_sim/simulation_base.py','几何控制':SOURCE/'rotor_tm_control/src/rotor_tm_control/controller.py'}
    hashes={k:hashlib.sha256(v.read_bytes()).hexdigest() for k,v in sourcefiles.items()}
    import simulation_base as module
    if hashlib.sha256(Path(module.__file__).read_bytes()).hexdigest()!=hashes['物理模型']:raise RuntimeError('运行物理模型并非固定原版')
    config={'控制器':args.controller,'非理想条件':args.condition,'随机种子':args.seed,'物理积分步_秒':dt,'控制周期_秒':control_dt,
        '控制候选参数':{'复合积分Ki_每二次方秒':1.,'复合积分c_每秒':1.,'补偿限幅_米每二次方秒':.8} if args.controller=='composite_filtered' else {'原积分Ki_每三次方秒':.35,'补偿限幅_米每二次方秒':.8},
        '配置文件快照':{f.name:yaml.safe_load(f.read_text(encoding='utf-8')) for f in sorted(profile.parent.glob('*.yaml'))},
        'NMPC设置':policy.nmpc.configuration() if policy.nmpc else None,
        '约束分配设置':dict(cone_degrees=policy.allocator.cone_degrees,min_vertical=policy.allocator.min_vertical,budget_ratio=policy.allocator.budget_ratio) if policy.allocator else None,
        '任务':mission.summary(),'模型':'直接调用RotorTM原始刚体绳索耦合EOM，张紧分支；外部RK4同步积分，无墙钟替代物理时间',
        '上游提交':COMMIT,'上游源码SHA256':hashes,'真实载荷质量_千克':pp.mass,'控制器估计载荷质量_千克':cp.mass,
        '非理想说明':{'mass_bias':'真实质量和惯量增15%，控制器不知情','sensor_delay':'位置噪声标准差0.005m、速度0.02m/s；全部反馈含姿态延迟40ms，压力测试','local_imu_delay':'位置噪声0.005m、速度0.02m/s；通信状态延迟40ms，各机自身姿态与角速度走当前本地IMU通道，无额外IMU噪声；与全通道延迟不是同一工况','ideal':'无额外误差'},
        '限制':'代理机型；allocated_filtered另有虚拟绳力层名义约束，不能替代实际推力/电机约束；对象输入只有总推力裁剪，无单桨混控与力矩上限；无松绳切换、碰撞、地面接触或完整风模型；mpc选项仅平动，coupled_nmpc为载荷绳索耦合预测但理想化姿态内环',
        '参数组':json.loads(profile.read_text(encoding='utf-8')),
        '参数':{'payload':yaml.safe_load((profile.parent/'payload.yaml').read_text()),'mechanism':yaml.safe_load((profile.parent/'mechanism.yaml').read_text())}}
    config['积分是否实际启用']=args.controller in ['integral','integral_filtered','composite_filtered','allocated_filtered']
    config['外部控制源码SHA256']={name:hashlib.sha256((BASE/name).read_bytes()).hexdigest() for name in ['synchronous_transport.py','allocated_geometric.py','constrained_allocation.py','control_candidates.py','coupled_prediction.py','coupled_nmpc.py','nmpc_policy.py']}
    (out/'初始参数与来源.json').write_text(json.dumps(config,ensure_ascii=False,indent=2),encoding='utf-8')
    rng=np.random.default_rng(args.seed);history=[];rows=[];failure=None;saturations=0;cpu=policy.cpu;feedback_rows=[];warmup=[];diagnostics=[]
    last_acc=np.zeros(3);max_residual=0.;last_print=time.monotonic();start_wall=time.monotonic();allocation_rows=[]
    force_limits=np.array([q.maxF for q in pu]);settle=2.
    maxsteps=int(np.ceil((mission.duration+settle)/control_dt))
    try:
        for step in range(maxsteps+1):
            t=step*control_dt-settle;x=plant.state
            measured=x.copy()
            if args.condition in ['sensor_delay','local_imu_delay']:
                for k in range(1+pp.nquad):
                    measured[13*k:13*k+3]+=rng.normal(0,.005,3)
                    measured[13*k+3:13*k+6]+=rng.normal(0,.02,3)
            history.append(measured)
            feedback=history[max(0,len(history)-5)].copy() if args.condition in ['sensor_delay','local_imu_delay'] else measured
            if args.condition=='local_imu_delay':
                for k in range(1,1+pp.nquad):feedback[13*k+6:13*k+13]=measured[13*k+6:13*k+13]
            ref=mission.sample(t)
            raw,moments=policy.command(feedback,mission,t,step)
            forces=np.clip(raw,0,force_limits)
            if policy.last_allocation is not None and t>=0 and step%5==0:
                from allocated_geometric import allocation_row
                allocation_rows.append(allocation_row(t,policy.last_allocation,raw,forces,force_limits))
            policy.previous_saturation=bool(np.any(abs(forces-raw)>1e-10))
            saturations+=int(np.count_nonzero(abs(forces-raw)>1e-10))
            plant.model.uav_F=forces;plant.model.uav_M=np.array(moments).T
            if step%5==0:
                feedback_rows.append([t,*x[:6],*feedback[:6],*policy.last_feedback[:6]])
                if t<0:warmup.append([t,*x])
            if t>=0 and step%5==0:
                diagnostics.append(policy.diagnostic_row(t,x,pp,raw,forces))
                q=x[6:10];tilt=np.degrees(np.arccos(np.clip(1-2*(q[1]**2+q[2]**2),-1,1)))
                row=[max(0,t),*x[:3],*ref[0],tilt,*q,*x[3:6],*ref[1]]
                for i in range(pp.nquad):row.extend([*x[13*(i+1):13*(i+2)],forces[i],*moments[i],.04 if args.condition in ['sensor_delay','local_imu_delay'] else 0.])
                rows.append(row)
            from rotor_tm_utils import utilslib
            R=utilslib.QuatToRot(x[6:10])
            residual=max(abs(np.linalg.norm(x[:3]+R@pp.rho_vec_list[:,i]-x[13*(i+1):13*(i+1)+3])-pp.cable_length[i]) for i in range(pp.nquad))
            max_residual=max(max_residual,float(residual))
            if not np.isfinite(x).all() or residual>.05 or np.linalg.norm(x[:3]-ref[0])>5:
                raise RuntimeError('数值或张紧约束/跟踪筛查越界，停止但保留真实记录')
            for sub in range(substeps):plant.step(step*control_dt+sub*dt,dt)
            if time.monotonic()-last_print>15:
                print(args.controller,args.condition,round(t,1),'/',round(mission.duration,1),flush=True);last_print=time.monotonic()
    except (Exception,KeyboardInterrupt) as exc:
        failure=repr(exc)
        if policy.nmpc is not None and hasattr(policy.nmpc,'last_failure'):
            (out/'NMPC失败现场.json').write_text(json.dumps(policy.nmpc.last_failure,ensure_ascii=False,indent=2),encoding='utf-8')
        if policy.allocator is not None and hasattr(policy.allocator,'last_problem'):
            context={k:v.tolist() for k,v in policy.allocator.last_problem.items()}
            context.update(任务时间_秒=float(t),异常=failure,
                           名义预算比例=policy.allocator.budget_ratio,
                           虚拟方向锥半角_度=policy.allocator.cone_degrees,
                           虚拟最小竖直分量_牛=policy.allocator.min_vertical)
            (out/'分配失败现场.json').write_text(json.dumps(context,ensure_ascii=False,indent=2),encoding='utf-8')
    finally:
        from nmpc_policy import write_records
        write_records(out,policy)
        if allocation_rows:
            from allocated_geometric import allocation_header
            with (out/'分配可行性.csv').open('w',encoding='utf-8-sig',newline='') as f:
                writer=csv.writer(f);writer.writerow(allocation_header());writer.writerows(allocation_rows)
        with (out/'控制误差诊断.csv').open('w',encoding='utf-8-sig',newline='') as f:
            writer=csv.writer(f);writer.writerow(diagnostic_header(pp.nquad));writer.writerows(diagnostics)
        with (out/'中文采样数据.csv').open('w',encoding='utf-8-sig',newline='') as f:
            writer=csv.writer(f);writer.writerow(csv_header(pp.nquad));writer.writerows(rows)
        with (out/'载荷反馈与估计.csv').open('w',encoding='utf-8-sig',newline='') as f:
            writer=csv.writer(f);writer.writerow(['任务时间_秒']+[k+a for k in ['真实','延迟测量','控制器估计'] for a in ['位置X_米','位置Y_米','位置Z_米','速度X_米每秒','速度Y_米每秒','速度Z_米每秒']]);writer.writerows(feedback_rows)
        if warmup:
            with (out/'预热阶段完整状态.csv').open('w',encoding='utf-8-sig',newline='') as f:
                writer=csv.writer(f);writer.writerow(['任务时间_秒']+['原版状态向量第%d项'%i for i in range(len(warmup[0])-1)]);writer.writerows(warmup)
        if rows:
            a=np.array(rows);err=np.linalg.norm(a[:,1:4]-a[:,4:7],axis=1)
            speed=np.linalg.norm(a[:,12:15],axis=1)
            # Column layout: quaternion=8:12, actual velocity=12:15.
            result={'控制器':args.controller,'条件':args.condition,'seed':args.seed,'异常':failure,'样本数':len(rows),
                '位置RMSE_米':float(np.sqrt(np.mean(err**2))),'最大位置误差_米':float(err.max()),
                '载荷倾角峰值_度':float(a[:,7].max()),'实际速度峰值_米每秒':float(speed.max()),
                '末段位置误差_米':float(err[-1]),'最大绳长残差_米':max_residual,
                '总推力裁剪次数':saturations,'墙钟耗时_秒':time.monotonic()-start_wall,
                '几何控制单周期CPU最大_秒':max(cpu) if cpu else None,
                '全控制单周期CPU最大_秒':max(cpu) if cpu else None,
                'MPC求解最大耗时_秒':max(mpc.solve_times) if mpc.solve_times else None,'MPC求解失败数':mpc.failures,
                '耦合NMPC求解次数':len(policy.nmpc.solve_times) if policy.nmpc else 0,
                '耦合NMPC失败次数':policy.nmpc.failures if policy.nmpc else 0,
                '耦合NMPC最大求解耗时_秒':max(policy.nmpc.solve_times) if policy.nmpc and policy.nmpc.solve_times else None,
                '时间一致性':historical_time_audit(a[:,0],a[:,1:4],a[:,12:15]),
                '上游源码未改变':all(hashlib.sha256(v.read_bytes()).hexdigest()==hashes[k] for k,v in sourcefiles.items())}
        else:result={'控制器':args.controller,'条件':args.condition,'seed':args.seed,'异常':failure,'样本数':0}
        (out/'结果摘要.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
        (out/'实验说明.md').write_text('# 同步物理时间控制对照\n\n'+json.dumps(config,ensure_ascii=False,indent=2)+'\n\n## 真实结果\n\n'+json.dumps(result,ensure_ascii=False,indent=2)+'\n\n本步没有真机认证；不将有限候选称为全局最优。',encoding='utf-8')
        print(out,json.dumps(result,ensure_ascii=False),flush=True)
    return out,result


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--controller',choices=['geometric','integral','mpc','integral_filtered','composite_filtered','allocated_filtered','coupled_nmpc'],default='geometric')
    ap.add_argument('--condition',choices=['ideal','mass_bias','sensor_delay','local_imu_delay'],default='ideal')
    ap.add_argument('--seed',type=int,default=0);ap.add_argument('--dt',type=float,default=.005);ap.add_argument('--laps',type=int,default=2)
    ap.add_argument('--output-kind',default='控制算法对照')
    ap.add_argument('--mission',choices=['eight','planned'],default='eight')
    args=ap.parse_args();out,result=run(args)
    raise SystemExit(1 if result.get('异常') else 0)
