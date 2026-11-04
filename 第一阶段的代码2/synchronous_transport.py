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
from control_candidates import PreviewMPC,IntegralCorrection,DelayedStateFilter,historical_time_audit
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
    def __init__(self,name,p,u,delayed=False,local_imu=False):
        from rotor_tm_control.controller import controller
        self.name,self.p,self.u=name,p,u
        self.controllers=[controller() for _ in u]
        self.integral=IntegralCorrection();self.mpc=PreviewMPC();self.last_acc=np.zeros(3)
        self.filter=DelayedStateFilter(local_imu=local_imu) if name=='integral_filtered' and delayed else None
        self.cpu=[];self.last_feedback=None
    def command(self,feedback,mission,t,step):
        if self.filter is not None:feedback=self.filter.update(feedback)
        self.last_feedback=feedback.copy()
        p,u=self.p,self.u
        pl,qd=assemble_feedback(feedback,p,mission.sample(t))
        if self.name in ['integral','integral_filtered']:
            pl['acc_des']+=self.integral.command(pl['pos_des'].ravel()-pl['pos'].ravel(),.01).reshape(3,1)
        elif self.name=='mpc':
            if step%10==0:
                preview=[mission.sample(t+(k+1)*self.mpc.dt) for k in range(self.mpc.N)]
                refs=np.array([np.r_[r[0],r[1]] for r in preview])
                self.last_acc=self.mpc.command(np.r_[pl['pos'].ravel(),pl['vel'].ravel()],refs,np.array([r[2] for r in preview]))
            pl['acc_des']=self.last_acc.reshape(3,1)-p.Kp@(pl['pos_des']-pl['pos'])-p.Kd@(pl['vel_des']-pl['vel'])
        tick=time.perf_counter();forces=[];moments=[]
        for i,c in enumerate(self.controllers):
            _,_,F,M,_,_=c.cooperative_suspended_payload_controller(pl,qd,p,u,i)
            forces.append(float(np.asarray(F[i]).item()));moments.append(np.asarray(M[i]).reshape(3))
        self.cpu.append(time.perf_counter()-tick)
        return np.asarray(forces),np.array(moments)


def run(args):
    from rotor_tm_control.controller import controller
    import yaml
    profile=BASE/'参数设置/论文参考三机科研平台_代理参数/profile.json'
    pp,pu=load_parameters(profile);cp,cu=load_parameters(profile)
    if args.condition=='mass_bias':
        # Plant is heavier; controller keeps its nominal estimate. Uniform density scaling.
        pp.mass*=1.15;pp.I*=1.15;pp.invI=np.linalg.inv(pp.I)
    plant=UpstreamPlant(pp,pu)
    policy=ControlPolicy(args.controller,cp,cu,delayed=args.condition in ['sensor_delay','local_imu_delay'],local_imu=args.condition=='local_imu_delay')
    mpc=policy.mpc
    if getattr(args,'mission','eight')=='planned':
        from route_planning import WaypointMission
        route=json.loads((BASE/'参数设置/运输任务/已知障碍规划任务.json').read_text(encoding='utf-8'))
        mission=WaypointMission(route['路线']['路径点_米'])
    else:mission=FigureEightMission(laps=args.laps)
    dt=args.dt;control_dt=.01
    substeps=int(round(control_dt/dt))
    if abs(substeps*dt-control_dt)>1e-12:raise ValueError('积分步须整除0.01秒控制周期')
    out=new_run_directory(BASE.parent/'数据','控制算法对照')
    sourcefiles={'物理模型':SOURCE/'rotor_tm_sim/src/rotor_tm_sim/simulation_base.py','几何控制':SOURCE/'rotor_tm_control/src/rotor_tm_control/controller.py'}
    hashes={k:hashlib.sha256(v.read_bytes()).hexdigest() for k,v in sourcefiles.items()}
    import simulation_base as module
    if hashlib.sha256(Path(module.__file__).read_bytes()).hexdigest()!=hashes['物理模型']:raise RuntimeError('运行物理模型并非固定原版')
    config={'控制器':args.controller,'非理想条件':args.condition,'随机种子':args.seed,'物理积分步_秒':dt,'控制周期_秒':control_dt,
        '任务':mission.summary(),'模型':'直接调用RotorTM原始刚体绳索耦合EOM，张紧分支；外部RK4同步积分，无墙钟替代物理时间',
        '上游提交':COMMIT,'上游源码SHA256':hashes,'真实载荷质量_千克':pp.mass,'控制器估计载荷质量_千克':cp.mass,
        '非理想说明':{'mass_bias':'真实质量和惯量增15%，控制器不知情','sensor_delay':'位置噪声标准差0.005m、速度0.02m/s；全部反馈含姿态延迟40ms，压力测试','local_imu_delay':'位置噪声0.005m、速度0.02m/s；通信状态延迟40ms，各机自身姿态与角速度走当前本地IMU通道，无额外IMU噪声；与全通道延迟不是同一工况','ideal':'无额外误差'},
        '限制':'代理机型；只有总推力裁剪，无单桨混控与力矩上限；无松绳切换、碰撞、地面接触或完整风模型；MPC只预测平动，非全系统NMPC',
        '参数组':json.loads(profile.read_text(encoding='utf-8')),
        '参数':{'payload':yaml.safe_load((profile.parent/'payload.yaml').read_text()),'mechanism':yaml.safe_load((profile.parent/'mechanism.yaml').read_text())}}
    (out/'初始参数与来源.json').write_text(json.dumps(config,ensure_ascii=False,indent=2),encoding='utf-8')
    rng=np.random.default_rng(args.seed);history=[];rows=[];failure=None;saturations=0;cpu=policy.cpu;feedback_rows=[];warmup=[]
    last_acc=np.zeros(3);max_residual=0.;last_print=time.monotonic();start_wall=time.monotonic()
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
            saturations+=int(np.count_nonzero(abs(forces-raw)>1e-10))
            plant.model.uav_F=forces;plant.model.uav_M=np.array(moments).T
            if step%5==0:
                feedback_rows.append([t,*x[:6],*feedback[:6],*policy.last_feedback[:6]])
                if t<0:warmup.append([t,*x])
            if t>=0 and step%5==0:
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
    except Exception as exc:failure=repr(exc)
    finally:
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
                'MPC求解最大耗时_秒':max(mpc.solve_times) if mpc.solve_times else None,'MPC求解失败数':mpc.failures,
                '时间一致性':historical_time_audit(a[:,0],a[:,1:4],a[:,12:15]),
                '上游源码未改变':all(hashlib.sha256(v.read_bytes()).hexdigest()==hashes[k] for k,v in sourcefiles.items())}
        else:result={'控制器':args.controller,'条件':args.condition,'seed':args.seed,'异常':failure,'样本数':0}
        (out/'结果摘要.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
        (out/'实验说明.md').write_text('# 同步物理时间控制对照\n\n'+json.dumps(config,ensure_ascii=False,indent=2)+'\n\n## 真实结果\n\n'+json.dumps(result,ensure_ascii=False,indent=2)+'\n\n本步没有真机认证；不将有限候选称为全局最优。',encoding='utf-8')
        print(out,json.dumps(result,ensure_ascii=False),flush=True)
    return out,result


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--controller',choices=['geometric','integral','mpc','integral_filtered'],default='geometric')
    ap.add_argument('--condition',choices=['ideal','mass_bias','sensor_delay','local_imu_delay'],default='ideal')
    ap.add_argument('--seed',type=int,default=0);ap.add_argument('--dt',type=float,default=.005);ap.add_argument('--laps',type=int,default=2)
    ap.add_argument('--mission',choices=['eight','planned'],default='eight')
    args=ap.parse_args();out,result=run(args)
    raise SystemExit(1 if result.get('异常') else 0)
