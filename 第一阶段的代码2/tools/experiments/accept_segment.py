"""Cold-start short native screens. Never used for acceptance."""
import json,sys
from pathlib import Path
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
import numpy as np
from accept_trial import trial,DATA,OUT,ROOT,digest
from plan_grade_report import frozen,table
import synchronous_transport as st
from research_experiment import apply_experiment,configure_bandwidth,configure_outer_bandwidth,make_actuators
from mountain_profile import flight_sensor,configure_case
from mountain_mission import make_mountain_mission
from mountain_physics import set_drag
from axial_cells import AxialCells
from force_measurements import SimulatedLoadCells
from blind_transport import Route,norm
import native_inner_force,plan_box,accept_control

def run(seed,name,budget,batch):
    if not batch.isalnum():raise ValueError(batch)
    job,_=trial(seed,budget,100,0,name)
    cfg=job.case_config
    d=DATA/batch/f'{seed}_{budget}_{name}'
    d.mkdir(parents=True,exist_ok=False)
    for p in [Path(__file__),Path(accept_control.__file__),Path(plan_box.__file__)]:
        (d/p.name).write_bytes(p.read_bytes())
    (d/'设置.json').write_text(json.dumps(cfg,ensure_ascii=False,indent=2),encoding='utf8')
    native_inner_force.small_box_least_squares=plan_box.solve_three
    profile=ROOT/'参数设置'/cfg['重载基准']
    p,u=st.load_parameters(profile)
    cp,cu=st.load_parameters(profile)
    apply_experiment(p,u,cp,cu,cfg)
    configure_bandwidth(cu,cfg['控制带宽'])
    configure_outer_bandwidth(cp,cfg['控制带宽'])
    plant=st.UpstreamPlant(p,u)
    policy=st.ControlPolicy(job.controller,cp,cu,delayed=True,local_imu=True)
    policy.filter=st.DelayedStateFilter(local_imu=True,attitude_prediction=cfg['延迟姿态预测'])
    policy.integral.gain=cfg['控制带宽']['积分增益_每三次方秒']
    configure_case(cfg,profile,profile,p,u,cp,cu,policy)
    sensor=flight_sensor(cfg,policy,job.seed)
    task=json.loads((ROOT/'参数设置/运输任务/山地圆柱运输任务.json').read_text(encoding='utf8'))
    task['廊道扰动']['随机阵风']['种子']=seed
    original,env=make_mountain_mission(task)
    set_drag(env,cfg)
    r=Route(original,251.)
    team=accept_control.choose(name)(r,cp,cu,cfg['未知扰动控制'])
    policy.preview=team
    axial=AxialCells(cfg['标量测力'],job.seed)
    cells=SimulatedLoadCells(seed=job.seed+100000,noise=.5)
    t0=127 if name in accept_control.PRELOAD else 139
    offset=(t0+2)*100
    f=frozen(seed)
    state=table(f,'原生物理状态',range(54))[offset//5]
    assert abs(state[0]-t0)<1e-8
    ctrl=table(f,'执行器请求与实际')[offset-1]
    plant.state=state[2:].copy()
    act=make_actuators(cfg['执行器'],p,u,ctrl[7:10])
    act.moment=ctrl[28:37].reshape(3,3).copy()
    plant.model.uav_F=act.force.copy()
    plant.model.uav_M=act.moment.T.copy()
    sensor.rng.standard_normal((offset,4,2,3))
    for _ in range(offset):
        axial.rng.normal(0,.5,3)
        axial.rng.random(3)
    r.progress=t0-.01
    team.last=team.static+(team.P@team.nominal(t0)).reshape(3,3)
    team.pos=team.rho+team.length*team.last/norm(team.last,axis=1)[:,None]
    history=[]
    reason=''
    try:
        for k in range(((161 if name in accept_control.RECOVERY else 155)-t0)*100+1):
            step=k+offset
            clock=step*.01
            t=clock-2
            x=plant.state
            env.apply(plant,t)
            z=sensor.sample(k,x.reshape(-1,13))
            policy.filter.delay=z.time-z.source_time
            m=z.feedback.ravel().copy()
            r.advance(t,team.goal)
            cells.sample(plant,clock)
            packet=axial.from_plant(k*.01,plant,cells,p)
            team.obs.observe(k*.01,z.source_time,m,packet)
            raw,M=policy.command(m,r,t,step)
            team.record(t,raw,M,0.)
            force,torque=act.step(raw,M,.01,clock)
            plant.model.uav_F=force
            plant.model.uav_M=torque.T
            policy.previous_saturation=team.over
            if k%5==0:
                diag=policy.diagnostic_row(t,x,p,raw,force)
                pos=x.reshape(4,13)[1:,:3]
                gap=norm(pos-np.roll(pos,1,axis=0),axis=1).min()
                history.append([t,norm(x[:3]-r.ref[0]),max(diag[5:35:10]),gap,raw.max(),
                    np.degrees(np.arccos(np.clip(1-2*(x[7]**2+x[8]**2),-1,1))),*x[:3]-r.ref[0],
                    *team.obs.extra,*getattr(team,'correction',np.zeros(2))])
                if gap<=4.5 or history[-1][1]>2.:
                    raise RuntimeError('机距或误差停止')
            for j in range(2):plant.step(k*.01+.005*j,.005)
    except RuntimeError as e:reason=str(e)
    h=np.array(history)
    np.savetxt(d/'区间.csv',h,delimiter=',',header='秒,位置米,绳向度,机距米,请求峰值牛,倾角度,偏差X米,偏差Y米,偏差Z米,估计X牛,估计Y牛,估计Z牛,修正X牛,修正Y牛',comments='',encoding='utf-8-sig')
    row=dict(风场=seed,方案=name,预算=budget,停止=reason,末时刻=t)
    if len(h):
        row.update(位置峰值米=h[:,1].max(),绳向峰值度=h[:,2].max(),最小机距米=h[:,3].min(),推力峰值牛=h[:,4].max(),载荷倾角度=h[:,5].max())
    (d/'区间结果.json').write_text(json.dumps(row,ensure_ascii=False),encoding='utf8')
    print(row,flush=True)

if __name__=='__main__':run(int(sys.argv[1]),*sys.argv[2:])
