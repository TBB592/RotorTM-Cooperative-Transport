"""Synchronous harness calling untouched RotorTM EOM and geometric control.

No ROS wall-clock integration. No state is assigned to the requested trajectory.
Uses the frozen native cooperative solve_ivp/RK23 block and cable events.
"""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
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
    p,u=read_params().system_setup(str(root/spec['文件']['payload']),str(root)+'/',str(root/spec['文件']['mechanism']),str(root/spec['文件']['gains']),str(root)+'/')
    from profile_selection import apply_capacity
    apply_capacity(spec,u)
    p.control_constraints=spec.get('控制约束',{})
    p.vehicle_geometry=spec.get('几何',{})
    return p,u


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
        angle=getattr(p,'vehicle_geometry',{}).get('名义绳索张开角_度',0.)
        if angle:
            from spread_formation import hover_configuration
            from scipy.spatial.transform import Rotation
            positions,forces=hover_configuration(p.rho_vec_list,p.cable_length,p.mass,[a.mass for a in u],angle,p.grav)
            for i,f in enumerate(forces):
                z=f/np.linalg.norm(f);xx=np.cross([0,1,0],z);xx/=np.linalg.norm(xx);rot=np.column_stack([xx,np.cross(z,xx),z])
                q=Rotation.from_matrix(rot).as_quat();self.state[13*(i+1):13*(i+1)+3]=positions[i];self.state[13*(i+1)+6:13*(i+1)+10]=np.r_[q[3],q[:3]];m.uav_F[i]=np.linalg.norm(f)
        # Initialize derivative side variables through the original routine.
        m.hybrid_cooperative_rigidbody_pl_transportationEOM(0.,self.state)
        from native_propagation import NativePropagation
        self.integration=NativePropagation(m)
    def derivative(self,t,x):
        return self.model.hybrid_cooperative_rigidbody_pl_transportationEOM(t,x)
    def step(self,t,dt):
        self.state=self.integration.step(t,dt,self.state)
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
        self.structure=None
        self.impulse=None
        self.preview=None
        self.integral_decay=1.
        from attitude_rate_feedforward import make_rate_controller
        self.controllers=[make_rate_controller() if name=='spread_inner_bounded_ff' else controller() for _ in u]
        self.integral=CompositeIntegral() if name=='composite_filtered' else IntegralCorrection(limit=2. if name in ['spread_integral','spread_force','spread_inner_bounded_ff','spread_inner_bounded','spread_inner_aware','spread_constrained'] else .8)
        from tension_feedback import TensionFeedback
        self.force_feedback=TensionFeedback(len(u)) if name=='spread_force' else None
        self.mpc=PreviewMPC();self.last_acc=np.zeros(3);self.previous_saturation=False
        self.filter=DelayedStateFilter(local_imu=local_imu) if name in ['spread_inner_bounded_ff','spread_inner_bounded','spread_inner_aware','spread_constrained','spread_force','spread_filtered','spread_integral','integral_filtered','composite_filtered','allocated_filtered','coupled_nmpc'] and delayed else None
        from norm_allocation import NormAllocator
        from native_inner_force import InnerAwareAllocator,BoundedInnerAllocator
        self.norm_allocator=BoundedInnerAllocator() if name in ['spread_inner_bounded','spread_inner_bounded_ff'] else InnerAwareAllocator() if name=='spread_inner_aware' else NormAllocator() if name=='spread_constrained' else None
        self.allocator=None;self.last_allocation=None
        if name=='allocated_filtered':
            from constrained_allocation import CableAllocator
            s=json.loads((BASE/'参数设置/约束分配设置.json').read_text(encoding='utf-8'))
            settings=dict(cone_degrees=s['虚拟方向锥半角_度'],min_vertical=s['虚拟绳力最小竖直分量_牛'],budget_ratio=s['名义推力预算比例'])
            settings.update(allocation_settings or {});self.allocator=CableAllocator(**settings)
        self.nmpc=None;self.nmpc_records=[];self.nmpc_plans=[];self.nmpc_tracking=[];self.nmpc_force_update=False
        if name=='coupled_nmpc':
            from coupled_nmpc import CoupledNMPC
            settings_path=BASE/'参数设置/NMPC设置.json'
            ns=json.loads(settings_path.read_text(encoding='utf-8')) if settings_path.exists() else {}
            ns.update(getattr(p,'control_constraints',{}).get('求解设置',{}))
            self.nmpc=nmpc_solver if nmpc_solver is not None else CoupledNMPC(p,u,horizon=ns.get('预测节点数',5),dt=ns.get('预测步长_秒',.2),jit=ns.get('即时编译',False),expand=ns.get('符号展开',False),curvature=ns.get('曲率近似','exact'),offset_compensation=ns.get('扰动增广',False),warm_start=ns.get('滚动对偶热启动',False),observer_tau=ns.get('扰动估计时间常数_秒',1.),observer_limit=ns.get('扰动力各轴限幅_牛',3.))
            self.nmpc.reset(p,u)
        self.cpu=[];self.cpu_records=[];self.last_feedback=None
    def command(self,feedback,mission,t,step,force_packet=None):
        full_tick=time.perf_counter()
        if self.impulse is not None:
            self.impulse.observe(step*.01,feedback[3:6],force_packet)
        if self.filter is not None:feedback=self.filter.update(feedback)
        self.last_feedback=feedback.copy()
        if self.nmpc is not None:self.nmpc.observe(feedback,t,timebase=step*.01)
        p,u=self.p,self.u
        pl,qd=assemble_feedback(feedback,p,mission.sample(t))
        if self.integral_decay!=1.:self.integral.value*=self.integral_decay
        if self.name=='composite_filtered':
            pl['acc_des']+=self.integral.command((pl['pos_des']-pl['pos']).ravel(),(pl['vel_des']-pl['vel']).ravel(),.01,enabled=not self.previous_saturation).reshape(3,1)
        elif self.name in ['spread_integral','spread_force','spread_inner_bounded_ff','spread_inner_bounded','spread_inner_aware','spread_constrained']:
            pl['acc_des']+=self.integral.command(pl['pos_des'].ravel()-pl['pos'].ravel(),.01,enabled=not self.previous_saturation).reshape(3,1)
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
        elif self.name in ['spread_geometric','spread_filtered','spread_integral','spread_force','spread_inner_bounded_ff','spread_inner_bounded','spread_inner_aware','spread_constrained']:
            from spread_formation import commands
            forces,moments,self.last_rotations,self.last_mu,self.last_spread_scale=commands(pl,qd,p,u,self.controllers,self.force_feedback,force_packet,step*.01,self.norm_allocator,self.structure,self.impulse,self.preview,t)
            tracker=getattr(self.preview,'tracker',None)
            if tracker and tracker.cfg.get('轴向'):
                tracker.time=t
                forces=tracker.apply(forces)
            damping=getattr(self.preview,'damping',None)
            if damping is not None:
                forces=damping.apply(t,pl,qd,self.preview.obs,forces)
            if self.norm_allocator is not None:self.last_allocation=self.norm_allocator.last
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
        self.cpu_records.append([float(t),time.perf_counter()-full_tick])
        return np.asarray(forces),np.array(moments)

    def notify_applied(self,forces):
        if self.nmpc is not None:self.nmpc.applied(self.last_feedback,forces)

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
        h+=['无人机%d姿态误差_度'%i,'无人机%d绳向误差_度'%i,'无人机%d请求与实际推力差_牛'%i]
        h+=['无人机%d期望四元数%s'%(i,a) for a in ['qw','qx','qy','qz']]
        h+=['无人机%d期望绳向%s'%(i,a) for a in 'XYZ']
    return h+['虚拟合力投影缺口_牛','虚拟合力矩投影缺口_牛米']


def run(args):
    from rotor_tm_control.controller import controller
    import yaml
    from profile_selection import profile_pair
    true_profile,profile=profile_pair(estimated=getattr(args,'profile',None),truth=getattr(args,'plant_profile',None))
    pp,pu=load_parameters(true_profile);cp,cu=load_parameters(profile)
    if args.condition=='mass_bias':
        # Plant is heavier; controller keeps its nominal estimate. Uniform density scaling.
        pp.mass*=1.15;pp.I*=1.15;pp.invI=np.linalg.inv(pp.I)
    from research_experiment import apply_experiment,make_actuators
    experiment=json.loads(Path(args.experiment).read_text(encoding='utf-8')) if getattr(args,'experiment',None) else {}
    if getattr(args,'case_config',None) is not None:
        if experiment:raise ValueError('参数文件与内存实验配置不可同时指定')
        experiment=args.case_config
    effective=apply_experiment(pp,pu,cp,cu,experiment)
    from research_experiment import configure_bandwidth,configure_outer_bandwidth
    configure_bandwidth(cu,experiment.get('控制带宽',{}))
    configure_outer_bandwidth(cp,experiment.get('控制带宽',{}))
    plant=UpstreamPlant(pp,pu)
    if experiment.get('初始速度标准差_米每秒',0.):
        perturb=np.random.default_rng(args.seed+200000).normal(0,experiment['初始速度标准差_米每秒'],3)
        for body in range(pp.nquad+1):plant.state[13*body+3:13*body+6]=perturb
    actuators=make_actuators(experiment.get('执行器',{}),pp,pu,plant.model.uav_F)
    policy=ControlPolicy(args.controller,cp,cu,delayed=args.condition in ['sensor_delay','local_imu_delay'],local_imu=args.condition=='local_imu_delay',allocation_settings=getattr(args,'allocation_settings',None),nmpc_solver=getattr(args,'nmpc_solver',None))
    policy.integral.gain=float(experiment.get('控制带宽',{}).get('积分增益_每三次方秒',policy.integral.gain))
    prediction=experiment.get('延迟姿态预测')
    if prediction is not None:
        if policy.filter is None:
            raise ValueError('延迟姿态预测要求启用有延迟的反馈工况')
        policy.filter=DelayedStateFilter(local_imu=args.condition=='local_imu_delay',
                                         attitude_prediction=prediction)
    mpc=policy.mpc
    from mountain_profile import configure_case
    baseline=configure_case(experiment,true_profile,profile,pp,pu,cp,cu,policy)
    from mountain_profile import flight_sensor
    sensor=flight_sensor(experiment,policy,args.seed) if baseline else None
    team=None
    blind=experiment.get('未知扰动控制')
    if blind and (not sensor or policy.structure is None or policy.impulse or getattr(args,'load_pose_estimator',None) or getattr(args,'mission',None)!='mountain' or experiment.get('允许额外稳定保持_秒')):
        raise ValueError('未知扰动试验要求山地独立反馈路径')
    environment=None;environment_rows=[]
    reference_mission = getattr(args, 'reference_mission', None)
    mission_kind = getattr(args, 'mission', 'eight')
    if reference_mission is not None:
        if mission_kind != 'basic':
            raise ValueError('外部参考只用于无场景的基础验证入口')
        mission = reference_mission
    elif mission_kind=='mountain':
        from mountain_mission import make_mountain_mission
        route=json.loads((BASE/'参数设置/运输任务/山地圆柱运输任务.json').read_text(encoding='utf-8'))
        if getattr(args,'speed',None) is not None:route['速度上限_米每秒']=args.speed
        if getattr(args,'acceleration',None) is not None:route['加速度上限_米每二次方秒']=args.acceleration
        if getattr(args,'jerk',None) is not None:route['jerk上限_米每三次方秒']=args.jerk
        if getattr(args,'wind_seed',None) is not None:
            route['廊道扰动']['随机阵风']['种子']=args.wind_seed
        mission,environment=make_mountain_mission(route)
        if '箱体阻力系数' in experiment:
            from mountain_physics import set_drag
            set_drag(environment,experiment)
        if blind:
            from blind_transport import Route,Team
            from axial_cells import AxialCells
            route_info=mission.summary()
            mission=Route(mission,blind['参考秒'])
            axial=AxialCells(experiment['标量测力'],args.seed)
            team_type=Team
            if '平衡分配' in blind:
                from equilibrium import EquilibriumTeam
                team_type=EquilibriumTeam
                if blind.get('单绳容错'):
                    from partial_tension import PartialTeam
                    team_type=PartialTeam
            team=team_type(mission,cp,cu,blind)
            if team.group=='G':
                from three_axis_proxy import CartesianProxy
                axial=CartesianProxy(experiment['标量测力'])
            if team.group not in ('A','F'):
                policy.preview=team
        elif experiment.get('风区预瞄'):
            from wind_preview import WindPreview
            if policy.impulse or policy.structure is None:raise ValueError('预瞄是独立候选')
            mission=WindPreview(mission,environment.config['廊道扰动'],cp,cu,experiment['风区预瞄'])
            if experiment['风区预瞄'].get('启用绳向预瞄',True):policy.preview=mission
    elif getattr(args,'mission','eight')=='corridor':
        from corridor_environment import make_mission
        route=json.loads((BASE/'参数设置/运输任务/三维廊道任务.json').read_text(encoding='utf-8'))
        mission,environment=make_mission(route)
    elif mission_kind=='planned':
        from known_obstacle_mission import make_known_obstacle_mission
        route=json.loads((BASE/'参数设置/运输任务/已知障碍规划任务.json').read_text(encoding='utf-8'))
        mission,environment=make_known_obstacle_mission(route,pp)
    elif getattr(args,'mission','eight')=='basic':
        from basic_transport import BasicMission
        mission=BasicMission(**experiment.get('基础任务',{}))
    else:mission=FigureEightMission(laps=args.laps)
    dt=args.dt;control_dt=.01
    substeps=int(round(control_dt/dt))
    if abs(substeps*dt-control_dt)>1e-12:raise ValueError('积分步须整除0.01秒控制周期')
    out=new_run_directory(BASE.parent/'数据',getattr(args,'output_kind','控制算法对照'))
    sourcefiles={'物理模型':SOURCE/'rotor_tm_sim/src/rotor_tm_sim/simulation_base.py','几何控制':SOURCE/'rotor_tm_control/src/rotor_tm_control/controller.py'}
    hashes={k:hashlib.sha256(v.read_bytes()).hexdigest() for k,v in sourcefiles.items()}
    import simulation_base as module
    if hashlib.sha256(Path(module.__file__).read_bytes()).hexdigest()!=hashes['物理模型']:raise RuntimeError('运行物理模型并非固定原版')
    departure=getattr(mission,'initial_position',None)
    if departure is not None:
        plant.state.reshape(-1,13)[:,:3]+=departure
    config={'控制器':args.controller,'非理想条件':args.condition,'随机种子':args.seed,'物理积分步_秒':dt,'控制周期_秒':control_dt,
        '控制候选参数':{'复合积分Ki_每二次方秒':1.,'复合积分c_每秒':1.,'补偿限幅_米每二次方秒':.8} if args.controller=='composite_filtered' else {'原积分Ki_每三次方秒':.35,'补偿限幅_米每二次方秒':.8},
        '真实参数组':json.loads(true_profile.read_text(encoding='utf-8')),
        '真实配置文件快照':{f.name:yaml.safe_load(f.read_text(encoding='utf-8')) for f in sorted(true_profile.parent.glob('*.yaml'))},
        '配置文件快照':{f.name:yaml.safe_load(f.read_text(encoding='utf-8')) for f in sorted(profile.parent.glob('*.yaml'))},
        'NMPC设置':policy.nmpc.configuration() if policy.nmpc else None,
        '约束分配设置':dict(cone_degrees=policy.allocator.cone_degrees,min_vertical=policy.allocator.min_vertical,budget_ratio=policy.allocator.budget_ratio) if policy.allocator else None,
        '任务':mission.report(route_info,False) if blind else mission.summary(),'模型':'直接执行固定RotorTM原生协同solve_ivp/RK23推进段；绳索guard和冲击复用原版，适配事件与同步物理时间','物理推进':plant.integration.metadata(),
        '上游提交':COMMIT,'上游源码SHA256':hashes,'真实载荷质量_千克':pp.mass,'控制器估计载荷质量_千克':cp.mass,
        '非理想说明':{'mass_bias':'真实质量和惯量增15%，控制器不知情','sensor_delay':'位置噪声标准差0.005m、速度0.02m/s；全部反馈含姿态延迟40ms，压力测试','local_imu_delay':'位置噪声0.005m、速度0.02m/s；通信状态延迟40ms，各机自身姿态与角速度走当前本地IMU通道，无额外IMU噪声；与全通道延迟不是同一工况','ideal':'无额外误差'},
        '限制':'代理机型；allocated_filtered另有虚拟绳力层名义约束，不能替代实际推力/电机约束；聚合执行器按配置启用，未建单桨混控；已接原生几何松紧事件，未验证松绳恢复控制；无环境碰撞、地面接触或完整风模型；mpc选项仅平动，coupled_nmpc为载荷绳索耦合预测但理想化姿态内环',
        '参数组':json.loads(profile.read_text(encoding='utf-8')),
        '参数':{'payload':yaml.safe_load((true_profile.parent/'payload.yaml').read_text()),'mechanism':yaml.safe_load((true_profile.parent/'mechanism.yaml').read_text())}}
    config['实际通信反馈']=sensor.configuration() if sensor else None;config['统一基准']=baseline;config['研究实验配置']=experiment;config['实际生效参数']=effective
    config['实际延迟姿态预测']=policy.filter.attitude_prediction if policy.filter else None
    if reference_mission is not None:
        import inspect
        reference_path = Path(inspect.getfile(type(reference_mission)))
        data = reference_path.read_bytes()
        config['外部参考源码'] = {'文件':reference_path.name, 'SHA256':hashlib.sha256(data).hexdigest()}
        (out/('参考源码快照_' + reference_path.name)).write_bytes(data)

    config['起始真实状态']=plant.state.tolist()
    config['执行器模型']=dict(启用=actuators is not None,逐机可用推力上限_牛=actuators.limits.tolist() if actuators is not None else None,说明='聚合一阶滞后/变化率与力矩预算敏感性，非FlyCart电机标定')
    config['控制候选参数'].update(实际积分Ki_每三次方秒=policy.integral.gain,实际积分限幅_米每二次方秒=policy.integral.limit)
    force_noise = float(getattr(args, 'force_noise_std', 0. if args.condition in ['ideal','mass_bias'] else .5))
    if team and team.group=='G':
        force_noise=float(experiment['标量测力']['噪声_牛'])
    if not np.isfinite(force_noise) or force_noise < 0:
        raise ValueError('力测量噪声标准差必须为非负有限值')
    config['模拟测力接口']={'坐标':'世界系，作用于载荷','采样周期_秒':control_dt,'噪声标准差_牛':force_noise,'量程_牛':1000.,'最小有效拉力_牛':.5,'说明':'仿真测量，非硬件标定；由上一保持输入及原生加速度生成'}
    estimator_type = getattr(args, 'load_pose_estimator', None)
    load_estimator = None
    if estimator_type is not None and sensor and sensor.delay_steps!=4:raise ValueError('测力估计器要求40ms延迟')
    if estimator_type is not None:
        import inspect
        load_estimator = estimator_type(cp.rho_vec_list.T, cp.cable_length)
        estimator_source = Path(inspect.getfile(estimator_type))
        source_bytes = estimator_source.read_bytes()
        config['载荷反馈估计'] = load_estimator.configuration()
        config['载荷反馈估计']['源码SHA256'] = hashlib.sha256(source_bytes).hexdigest()
        (out/('估计器源码快照_' + estimator_source.name)).write_bytes(source_bytes)
        load_estimate_rows, force_history = [], []
    config['受力反馈候选']={'启用':policy.force_feedback is not None,'比例增益':.1,'限幅_牛':10.,'变化率_牛每秒':100.,'超时_秒':.05}
    config['积分是否实际启用']=args.controller in ['spread_inner_bounded_ff','spread_inner_bounded','spread_inner_aware','spread_constrained','spread_force','spread_integral','integral','integral_filtered','composite_filtered','allocated_filtered']
    config['外部控制源码SHA256']={name:hashlib.sha256(source_file(name).read_bytes()).hexdigest() for name in ['synchronous_transport.py','allocated_geometric.py','constrained_allocation.py','control_candidates.py','coupled_prediction.py','coupled_nmpc.py','nmpc_policy.py','native_propagation.py','disturbance_observer.py','spread_formation.py','mountain_mission.py','corridor_environment.py','known_obstacle_mission.py','artificial_potential.py','wind_course.py','profile_selection.py','native_wrench.py','mountain_physics.py','mountain_profile.py','mountain_feedback.py','impulse_compensation.py','wind_preview.py','force_measurements.py','tension_feedback.py','norm_allocation.py','native_inner_force.py','attitude_rate_feedforward.py','actuator_dynamics.py','research_experiment.py','basic_transport.py','stable_finish.py']}
    if team:
        if team.tracker:
            config['外部控制源码SHA256']['reserve_tracking.py']=hashlib.sha256(source_file('reserve_tracking.py').read_bytes()).hexdigest()
        if '平衡分配' in blind:
            config['外部控制源码SHA256']['equilibrium.py']=hashlib.sha256(source_file('equilibrium.py').read_bytes()).hexdigest()
        if blind.get('单绳容错'):
            config['外部控制源码SHA256']['partial_tension.py']=hashlib.sha256(source_file('partial_tension.py').read_bytes()).hexdigest()
        for name in ['axial_cells.py','blind_transport.py','three_axis_proxy.py','cable_damping.py']:
            config['外部控制源码SHA256'][name]=hashlib.sha256(source_file(name).read_bytes()).hexdigest()
        config['控制输入']='名义参数、路线、测量状态与同步标量拉力。预报字段仅供误报试验，不输入控制器。'
        if team.group=='G':
            config['控制输入']='G 组使用带噪声与时延的世界系三维测力代理'
        if team.group in ('A','F'):
            config['控制输入']='几何控制与积分，不使用测力或气象，标量力及估计量仅作旁路记录'
    snapshots=out/'控制源码快照';snapshots.mkdir(exist_ok=True)
    for name in config['外部控制源码SHA256']:(snapshots/name).write_bytes(source_file(name).read_bytes())
    config['控制增益生效值']=[dict(Kpe=a.Kpe.tolist(),Kde=a.Kde.tolist(),Kxi=a.Kxi.tolist(),Kw=a.Kw.tolist()) for a in cu]
    (out/'初始参数与来源.json').write_text(json.dumps(config,ensure_ascii=False,indent=2),encoding='utf-8')
    from force_measurements import SimulatedLoadCells
    load_cells=SimulatedLoadCells(seed=args.seed+100000,noise=force_noise)
    rng=np.random.default_rng(args.seed);history=[];rows=[];failure=None;saturations=0;cpu=policy.cpu;feedback_rows=[];warmup=[];diagnostics=[]
    last_acc=np.zeros(3);max_residual=0.;last_print=time.monotonic();start_wall=time.monotonic();allocation_rows=[]
    force_limits=actuators.limits if actuators is not None else np.array([q.maxF for q in pu]);settle=2.
    from stable_finish import StableFinish
    finish=StableFinish();finish_ready=False
    extra_hold=float(experiment.get('允许额外稳定保持_秒',0.))
    if not 0<=extra_hold<=60:raise ValueError('Extra hold must be within 0..60 seconds')
    nominal_duration=mission.duration
    maxsteps=int(np.ceil(((300. if team else mission.duration)+extra_hold+settle)/control_dt))
    completed=False
    try:
        for step in range(maxsteps+1):
            t=step*control_dt-settle;x=plant.state
            if environment is not None:
                fext,mext=environment.apply(plant,max(0,t))
                hits=environment.collision(x,pp,pp.vehicle_geometry['无人机保守球半径_米'],np.linalg.norm(pp.vehicle_geometry['箱体尺寸_米'])/2)
                if step%5==0:environment_rows.append([t,*fext,*mext,len(hits),*plant.model.ext_force,*plant.model.ext_torque])
                if step%5==0 and hasattr(environment,'air'):environment.air.record(t)
                if hits:raise RuntimeError('几何安全筛查停止:'+','.join(hits))
            measured=x.copy()
            age=.04 if args.condition in ['sensor_delay','local_imu_delay'] else 0.
            if sensor is not None:
                packet=sensor.sample(step,x.reshape(-1,13))
                feedback=packet.feedback.ravel().copy()
                age=packet.time-packet.source_time
                policy.filter.delay=age
            else:
                if args.condition in ['sensor_delay','local_imu_delay']:
                    for k in range(1+pp.nquad):
                        measured[13*k:13*k+3]+=rng.normal(0,.005,3)
                        measured[13*k+3:13*k+6]+=rng.normal(0,.02,3)
                history.append(measured)
                feedback=history[max(0,len(history)-5)].copy() if args.condition in ['sensor_delay','local_imu_delay'] else measured
                if args.condition=='local_imu_delay':
                    for k in range(1,1+pp.nquad):feedback[13*k+6:13*k+13]=measured[13*k+6:13*k+13]
            if team:
                tick_route=time.perf_counter()
                mission.advance(t,team.goal)
                route_elapsed=time.perf_counter()-tick_route
            ref=mission.sample(t)
            clock = step*control_dt
            force_packet=load_cells.sample(plant,clock)
            if load_estimator is not None:
                # Reconstruct at the time of the position sample, before the controller's delay filter.
                force_history.append(force_packet)
                if len(force_history) > 5:
                    force_history.pop(0)
                lagged = args.condition in ['sensor_delay','local_imu_delay']
                aligned_force = force_history[0] if lagged else force_packet
                position_timestamp = (max(0,step-4) if lagged else step)*control_dt
                uav_feedback = feedback[13:].reshape(pp.nquad,13)
                estimate = load_estimator.update(uav_feedback[:,:3],position_timestamp,aligned_force,clock)
                feedback = np.concatenate((estimate, uav_feedback.ravel()))
            if team:
                if team.group=='G':
                    force_packet=axial.push(force_packet,clock)
                else:
                    force_packet=axial.from_plant(clock,plant,load_cells,pp)
                tick_team=time.perf_counter()
                team.obs.observe(clock,packet.source_time,feedback,force_packet)
            raw,moments=policy.command(feedback,mission,t,step,None if team else force_packet)
            if team:
                team.record(t,raw,moments,route_elapsed+time.perf_counter()-tick_team)
            if load_estimator is not None and t>=0 and step%5==0:
                observed = policy.last_feedback[:13]
                q1, q2 = x[6:10], observed[6:10]
                match = abs(q1@q2)/(np.linalg.norm(q1)*np.linalg.norm(q2))
                pose_error = np.degrees(2*np.arccos(np.clip(match,0.,1.)))
                load_estimate_rows.append([t,position_timestamp,clock-position_timestamp,
                    load_estimator.fit_error,*observed,
                    np.linalg.norm(observed[:3]-x[:3]),pose_error,
                    np.linalg.norm(observed[3:6]-x[3:6]),np.linalg.norm(observed[10:13]-x[10:13])])
            limited_forces=np.clip(raw,0,force_limits);forces=limited_forces.copy()
            if actuators is not None:forces,moments=actuators.step(raw,moments,control_dt,step*control_dt)
            if policy.last_allocation is not None and t>=0 and step%5==0:
                from allocated_geometric import allocation_row
                allocation_rows.append(allocation_row(t,policy.last_allocation,raw,forces,force_limits))
            policy.previous_saturation=team.over if team else bool(np.any(abs(limited_forces-raw)>1e-10) or (actuators is not None and actuators.saturated))
            policy.notify_applied(forces)
            saturations+=int(np.count_nonzero(abs(limited_forces-raw)>1e-10))
            plant.model.uav_F=forces;plant.model.uav_M=np.array(moments).T
            if step%5==0:
                plant.integration.sample(t,x)
                feedback_rows.append([t,*x[:6],*feedback[:6],*policy.last_feedback[:6]])
                if t<0:warmup.append([t,*x])
            if t>=0 and step%5==0:
                diagnostics.append(policy.diagnostic_row(t,x,pp,raw,forces))
                q=x[6:10];tilt=np.degrees(np.arccos(np.clip(1-2*(q[1]**2+q[2]**2),-1,1)))
                row=[max(0,t),*x[:3],*ref[0],tilt,*q,*x[3:6],*ref[1]]
                for i in range(pp.nquad):row.extend([*x[13*(i+1):13*(i+2)],forces[i],*moments[i],age])
                rows.append(row)
            from rotor_tm_utils import utilslib
            R=utilslib.QuatToRot(x[6:10])
            residual=plant.integration.geometry_error(x)
            max_residual=max(max_residual,float(residual))
            if not np.isfinite(x).all() or residual>.05 or np.linalg.norm(x[:3]-ref[0])>5:
                raise RuntimeError('数值或张紧约束/跟踪筛查越界，停止但保留真实记录')
            if extra_hold>0 and t>=getattr(mission,'motion_duration',nominal_duration):
                quat=x[6:10]/np.linalg.norm(x[6:10]);angle=np.degrees(2*np.arccos(np.clip(abs(quat[0]),0,1)))
                finish_ready=finish.update(t,np.linalg.norm(x[:3]-ref[0]),angle,np.linalg.norm(x[3:6]))
                if t>=nominal_duration and finish_ready and step%5==0:break
            if team and mission.progress>=mission.duration and step%5==0:
                completed=True
                break
            for sub in range(substeps):plant.step(step*control_dt+sub*dt,dt)
            if time.monotonic()-last_print>15:
                print(args.controller,args.condition,round(t,1),'/',round(300. if team else mission.duration+extra_hold,1),flush=True);last_print=time.monotonic()
    except (Exception,KeyboardInterrupt) as exc:
        failure=repr(exc)
        if policy.norm_allocator is not None and policy.norm_allocator.last_failure is not None:
            (out/'约束分配失败现场.json').write_text(json.dumps(policy.norm_allocator.last_failure,ensure_ascii=False,indent=2),encoding='utf-8')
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
        if extra_hold>0:
            if failure is None and not finish_ready:failure='在允许的额外保持期限内未满足连续稳定条件'
            config['任务']['原计划总任务时间_秒']=nominal_duration
            config['任务']['总任务时间_秒']=float(max(0,t))
            config['稳定保持监测']={'允许延长上限_秒':extra_hold,'实际延长_秒':max(0.,float(t)-nominal_duration),'连续稳定监测通过':finish_ready,'说明':'评价用真实状态决定记录何时结束，不作为控制器参数或强制状态'}
            (out/'初始参数与来源.json').write_text(json.dumps(config,ensure_ascii=False,indent=2),encoding='utf-8')
        if team:
            if not completed and not failure:failure='任务超过300秒'
            config['任务']=mission.report(route_info,completed)
            (out/'初始参数与来源.json').write_text(json.dumps(config,ensure_ascii=False,indent=2),encoding='utf-8')
            team.save(out/'未知扰动反馈.csv')
            if team.tracker and team.tracker.allocation:
                with (out/'推力余量优化.csv').open('w',encoding='utf-8-sig',newline='') as file:
                    wr=csv.writer(file)
                    wr.writerow(['任务时间_秒']+[key+str(i)+'_牛' for key in ('原建议','分配请求','重分配变化') for i in (1,2,3)]+['竖向支撑变化_牛'])
                    wr.writerows(team.tracker.allocation)
            if team.tracker and team.tracker.rows:
                with (out/'余量与张力分配.csv').open('w',encoding='utf-8-sig',newline='') as file:
                    wr=csv.writer(file)
                    wr.writerow(['任务时间_秒','激活比例','分配比例']+[name+str(i)+'_牛' for name in ('修正前余量','轴向推力修正','预测张力变化','修正后余量') for i in (1,2,3)]+[name+str(i) for name in ('回溯前力矩比','回溯后力矩比') for i in (1,2,3)])
                    wr.writerows(team.tracker.rows)
            if team.damping:
                team.damping.save(out/'差动阻尼.csv')
        load_cells.save(out/'挂点测力反馈.csv')
        if hasattr(environment,'air') and environment.air.rows:environment.air.save(out)
        if load_estimator is not None:
            with (out/'载荷位姿估计误差.csv').open('w',encoding='utf-8-sig',newline='') as f:
                writer=csv.writer(f)
                writer.writerow(['任务时间_秒','测量物理时间_秒','测量年龄_秒','吊点拟合RMS_米']
                    +[f'估计状态{i}' for i in range(13)]
                    +['位置误差_米','完整姿态误差_度','速度误差_米每秒','角速度误差_弧度每秒'])
                writer.writerows(load_estimate_rows)
        if policy.impulse is not None:policy.impulse.save(out/'冲量补偿.csv')
        if actuators is not None:actuators.save(out/'执行器请求与实际.csv')
        if policy.force_feedback is not None:policy.force_feedback.save(out/'受力反馈修正.csv')
        plant.integration.write(out)
        if environment is not None:
            with (out/'廊道扰动与几何检查.csv').open('w',encoding='utf-8-sig',newline='') as f:
                w=csv.writer(f);w.writerow(['任务时间_秒']+['外力世界系'+a+'_牛' for a in 'XYZ']+['外力矩机体系'+a+'_牛米' for a in 'XYZ']+['保守碰撞数']+['原生外力字段'+a+'_牛' for a in 'XYZ']+['原生外力矩字段'+a+'_牛米' for a in 'XYZ']);w.writerows(environment_rows)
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
                '末段位置误差_米':float(err[-1]),'最大绳长残差_米':max_residual,'松紧切换事件数':sum(e['类型']=='松紧事件' for e in plant.integration.events),'原生推进末物理时间_秒':plant.integration.time,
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
    if rows:
        try:
            from upstream_analysis import analyze
            analyze(out)
        except Exception as exc:(out/'图片生成失败.txt').write_text(repr(exc),encoding='utf-8')
    if rows:
        try:
            from plot_force_feedback import plot
            plot(out)
        except Exception as exc:(out/'测力图生成失败.txt').write_text(repr(exc),encoding='utf-8')
    if baseline and rows:
        from assess_stage_completion import evaluate
        stage=evaluate(out)
        result['统一验收通过']=stage['通过']
        result['执行器限速周期数']=actuators.rate_count if actuators else None
        (out/'结果摘要.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
        print('完整阶段验收',stage['通过'],[k for k,v in stage['各项'].items() if not v],flush=True)
    from simple_results import publish_safely
    publish_safely(out)
    return out,result


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--controller',choices=['spread_inner_bounded_ff','spread_inner_bounded','spread_inner_aware','spread_constrained','spread_force','spread_filtered','spread_integral','spread_geometric','geometric','integral','mpc','integral_filtered','composite_filtered','allocated_filtered','coupled_nmpc'],default='geometric')
    ap.add_argument('--condition',choices=['ideal','mass_bias','sensor_delay','local_imu_delay'],default='ideal')
    ap.add_argument('--seed',type=int,default=0);ap.add_argument('--dt',type=float,default=.005);ap.add_argument('--laps',type=int,default=2)
    ap.add_argument('--profile',default=None)
    ap.add_argument('--plant-profile',default=None)
    ap.add_argument('--output-kind',default='控制算法对照')
    ap.add_argument('--acceleration',type=float,default=None);ap.add_argument('--jerk',type=float,default=None)
    ap.add_argument('--speed',type=float,default=None)
    ap.add_argument('--mission',choices=['basic','eight','planned','corridor','mountain'],default='eight')
    ap.add_argument('--wind-seed',type=int,default=None)
    ap.add_argument('--experiment',default=None)
    args=ap.parse_args();out,result=run(args)
    raise SystemExit(1 if result.get('异常') else 0)
