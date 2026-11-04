"""Controlled transport comparison from a hover initial condition, without ROS."""
import argparse,copy,csv,json,math,sys,tempfile,time,hashlib
from pathlib import Path
import numpy as np
BASE=Path(__file__).resolve().parent;REPO=BASE/'RotorTM-Python-ROS'
sys.path[:0]=[str(REPO/'rotor_tm_control/src/rotor_tm_control'),str(REPO/'rotor_tm_control/src'),
    str(REPO/'rotor_tm_utils/src'),str(REPO/'rotor_tm_traj/traj')]
from run_takeoff_optimization import create_model
from full_parameter_config import generate,read_current,runtime_root
from practical_parameters import inputs_for,build
from rotor_tm_utils.read_params import read_params
from rotor_tm_control.effective_parameters import match_rope_endpoint_parameters
from rotor_tm_control.controller import controller
from rotor_tm_control.tension_feedback import TensionFeedback
from rotor_tm_control.height_bias import HeightBiasIntegrator
from rotor_tm_utils.coupled_mechanics import cable_direction_state
from bounded_actuator import QuadWrenchActuator
from traj import traj
from circle_mission import closed_circle_timing


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--config',required=True);ap.add_argument('--out',required=True)
    ap.add_argument('--enabled',type=int,choices=[0,1],required=True);ap.add_argument('--mass',type=float);ap.add_argument('--speed',type=float)
    args=ap.parse_args();c=json.loads(Path(args.config).read_text(encoding='utf-8-sig'))
    s=inputs_for(c)
    if args.mass is not None:s['mass_kg']=args.mass
    if args.speed is not None:s['speed_m_s']=args.speed
    c,check=build(c,s);model,uavs=create_model(c)
    with tempfile.TemporaryDirectory() as td:
        d=Path(td);files,_=generate(c,d,Path('/isolated'))
        for name,raw in files.items():p=d/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(raw)
        pp,up=read_params().system_setup(str(d/'nominal/payload.yaml'),str(d/'nominal/uav_params')+'/',str(d/'nominal/mechanism.yaml'),str(d/'gains/payload.yaml'),str(d/'gains')+'/')
        if c['launch']['match_rope_parameters']:match_rope_endpoint_parameters(pp,up,c['nominal']['rope']['material']['linear_density_kg_per_m'])
    controls=[controller() for _ in uavs];bias=[HeightBiasIntegrator(c['launch']['height_bias_gain'],c['launch']['height_bias_limit']) for _ in uavs]
    for ctrl in controls:
        ctrl.dynamic_feedforward_enabled=bool(args.enabled)
        ctrl.tension_feedback=TensionFeedback(**c['feedback']);ctrl.tension_feedback_enabled=c['launch']['tension_feedback']
    motors=[QuadWrenchActuator(u.arm_length,u.maxF,c['launch']['yaw_force_ratio']) for u in uavs]
    mission=c['mission'];timing=closed_circle_timing(mission['period_s'],mission['turns'],mission['angular_acceleration_rad_s2'])
    reference=traj();reference.circle_angular_acceleration=mission['angular_acceleration_rad_s2']
    reference.circle(0,np.array([0.,0.,mission['height_m']]),mission['radius_m'],mission['period_s'],timing['cruise_duration_s'])
    # Hover is only an initial condition. Thereafter the plant is never assigned.
    zdelta=mission['height_m']-model.state[2];b=model.state[:model.body_size].reshape(4,13);b[:,2]+=zdelta
    dt=c['physical']['rope']['numerics']['simulation_step_s'];duration=3+reference.tf+mission['hold_s']
    applied=np.zeros(3);rows=[];start=time.monotonic();no_write=True;failed=None
    header=['时间_秒','参考X_米','参考Y_米','参考Z_米','实际X_米','实际Y_米','实际Z_米','位置误差_米','载荷倾角_度','实际速度_米每秒']
    header += ['实际推力%d_牛'%i for i in range(1,4)]+['拉力%d_牛'%i for i in range(1,4)]+['推力需求%d_牛'%i for i in range(1,4)]
    for k in range(math.ceil(duration/dt)+1):
        t=k*dt;b,_,R,points,velocities,_=model.geometry();diag=model.diagnostics()
        if t<=3:
            ref={'pos_des':np.array([0.,0.,mission['height_m']]),'vel_des':np.zeros(3),'acc_des':np.zeros(3),'jrk_des':np.zeros(3),'quat_des':np.array([1.,0.,0.,0.]),'omega_des':np.zeros(3)}
        else:
            reference.circle(t-3);ref=reference.state_struct
        ql={key:np.asarray(v).reshape(-1,1) for key,v in ref.items()}
        ql.update(pos=b[0,:3].reshape(3,1),vel=b[0,3:6].reshape(3,1),quat=b[0,6:10].reshape(4,1),rot=R[0],omega=b[0,10:13].reshape(3,1),sample_time=t)
        qd={}
        for i in range(3):
            rho=pp.rho_vec_list[:,i];relative=b[0,:3]+R[0]@rho-b[i+1,:3]
            relvel=b[0,3:6]+R[0]@np.cross(b[0,10:13],rho)-b[i+1,3:6]
            xi,xidot=cable_direction_state(relative,relvel)
            qd[i]={'pos':b[i+1,:3].reshape(3,1),'vel':b[i+1,3:6].reshape(3,1),'quat':b[i+1,6:10].reshape(4,1),'omega':b[i+1,10:13].reshape(3,1),'rot':R[i+1],
                'xi':xi.reshape(3,1),'xidot':xidot.reshape(3,1),'xixiT':np.outer(xi,xi),'sample_time':t}
        fs=[];Ms=[];before=model.state.copy()
        for i,ctrl in enumerate(controls):
            now=time.monotonic();force=diag['top_tension'][i]*(points[i,0]-points[i,-1])/np.linalg.norm(points[i,0]-points[i,-1])
            ctrl.tension_feedback.update(force,t,now)
            ctrl.height_acceleration_bias=bias[i].update(float(ql['pos_des'][2,0]-b[0,2]),t,c['launch']['height_bias'],bool(np.any(applied>=.98*np.array([u.maxF for u in uavs]))),bool(np.any(applied<=.001)))
            _,_,F,M,_,_=ctrl.cooperative_suspended_payload_controller(copy.deepcopy(ql),copy.deepcopy(qd),pp,up,i)
            fs.append(float(F[i]));Ms.append(np.asarray(M[i]).reshape(3))
        no_write=no_write and np.array_equal(before,model.state)
        out=[a.apply(f,m) for a,f,m in zip(motors,fs,Ms)];applied=np.array([v[0] for v in out]);moments=np.array([v[1] for v in out])
        error=float(np.linalg.norm(b[0,:3]-ql['pos_des'].reshape(3)));q=b[0,6:10]
        tilt=float(np.degrees(np.arccos(np.clip(1-2*(q[1]**2+q[2]**2),-1,1))))
        rows.append([t,*ql['pos_des'].reshape(3),*b[0,:3],error,tilt,float(np.linalg.norm(b[0,3:6])),*applied,*diag['top_tension'],*fs])
        if error>10 or tilt>80:failed='位置或倾角超过诊断停止范围';break
        model.step(dt,applied,moments)
        if k%1000==0:print('feedforward',args.enabled,'mass',s['mass_kg'],'speed',s['speed_m_s'],'t',round(t,1),'error',round(error,4),flush=True)
    out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
    with (out/'中文采样数据.csv').open('w',newline='',encoding='utf-8-sig') as f:w=csv.writer(f);w.writerow(header);w.writerows(rows)
    a=np.asarray(rows);moving=(a[:,0]>=3)&(a[:,0]<=3+reference.tf);final=a[:,0]>=duration-2
    limits=np.array([u.maxF for u in uavs]);sat=np.any(a[:,16:19]>=limits,axis=1)
    result={'方法':'动态方向与姿态前馈' if args.enabled else '原控制','数据性质':'隔离理想测量数值仿真，从悬停初态开始，不含起飞',
        '质量_千克':s['mass_kg'],'参考速度_米每秒':s['speed_m_s'],'绳长_米':s['lengths_m'],
        '运输位置RMSE_米':float(np.sqrt(np.mean(a[moving,7]**2))),'最大误差_米':float(a[:,7].max()),'最大倾角_度':float(a[:,8].max()),
        '推力需求触顶累计_秒':float(sat.sum()*dt),'末段最大误差_米':float(a[final,7].max()) if final.any() else None,
        '模拟时长_秒':float(a[-1,0]),'计算耗时_秒':time.monotonic()-start,'控制器未写入实际状态':no_write,'提前停止原因':failed,
        '源码SHA256':{name:hashlib.sha256((REPO/'rotor_tm_control/src/rotor_tm_control'/name).read_bytes()).hexdigest() for name in ['controller.py','reference_kinematics.py']}}
    (out/'结果摘要.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    (out/'初始参数.json').write_text(json.dumps(c,ensure_ascii=False,indent=2),encoding='utf-8')
    (out/'数据说明.md').write_text('# 运输控制对照\n\n'+json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False),flush=True)


if __name__=='__main__':main()
