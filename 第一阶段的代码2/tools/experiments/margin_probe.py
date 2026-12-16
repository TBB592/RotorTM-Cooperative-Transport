"""Development only: cold-start the original plant from an archived mid-route state.
No segment output is eligible for mission acceptance. Use the independent full runner.
"""
import sys,json,os
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
import project_paths
from synchronous_transport import UpstreamPlant,ControlPolicy,load_parameters,DelayedStateFilter
from research_experiment import apply_experiment,configure_bandwidth,configure_outer_bandwidth,make_actuators
from mountain_profile import flight_sensor,configure_case
from mountain_mission import make_mountain_mission
from mountain_physics import set_drag
from axial_cells import AxialCells
from force_measurements import SimulatedLoadCells
from blind_transport import Route,Team
from blind_pairs import configuration,DEVELOPMENT
from multiprocessing import get_context
import numpy as np
from week2_report import BASE,matrix
norm=np.linalg.norm
OUT=ROOT.parent/'报告/三四周抗扰_20261214'


def preload(i):
    from margin_trials import KIND, DEV, UNSEEN
    directory=BASE.parent/KIND/list({**DEV,**UNSEEN})[i]
    f=next(directory.glob('第0001次*'))
    t=119
    k=(t+2)*100
    a=matrix(f,'原生物理状态',range(54))[k//5,2:]
    b=matrix(f,'执行器请求与实际')[k-1]
    c=matrix(f,'未知扰动反馈',[23,24])[k-2:k]
    return t,a,b,c


def simulate(pair):
    i,params=pair
    seed,wind=DEVELOPMENT[i]
    cfg=configuration('风廊','E',version=3)
    blind=cfg['未知扰动控制']
    blind.update(json.loads((ROOT/'参数设置/五六周余量候选.json').read_text(encoding='utf8')))
    for key,value in params.items():
        if key=='余量控制':
            blind[key].update(value)
        else:
            blind[key]=value
    profile=ROOT/'参数设置'/cfg['重载基准']
    p,u=load_parameters(profile)
    cp,cu=load_parameters(profile)
    apply_experiment(p,u,cp,cu,cfg)
    configure_bandwidth(cu,cfg['控制带宽'])
    configure_outer_bandwidth(cp,cfg['控制带宽'])
    plant=UpstreamPlant(p,u)
    policy=ControlPolicy('spread_integral',cp,cu,delayed=True,local_imu=True)
    policy.filter=DelayedStateFilter(local_imu=True,attitude_prediction='constant_rate')
    policy.integral.gain=.02
    configure_case(cfg,profile,profile,p,u,cp,cu,policy)
    sensor=flight_sensor(cfg,policy,seed)
    route=json.loads((ROOT/'参数设置/运输任务/山地圆柱运输任务.json').read_text(encoding='utf8'))
    route['廊道扰动']['随机阵风']['种子']=wind
    original,env=make_mountain_mission(route)
    set_drag(env,cfg)
    r=Route(original,201)
    cls=Team
    if '内力' in blind['余量控制']:
        from spacing_probe import InternalTeam
        cls=InternalTeam
    if '相对运动' in blind['余量控制']:
        from unittest.mock import patch
        from spacing_probe import Spacing
        with patch('reserve_tracking.ReserveTracking',Spacing):
            team=cls(r,cp,cu,blind)
    else:
        team=cls(r,cp,cu,blind)
    policy.preview=team
    axial=AxialCells(cfg['标量测力'],seed)
    cells=SimulatedLoadCells(seed=seed+100000,noise=.5)
    t0,state,ctrl,prog=initial[i]
    plant.state=state.copy()
    act=make_actuators(cfg['执行器'],p,u,ctrl[7:10])
    act.moment=ctrl[28:37].reshape(3,3).copy()
    plant.model.uav_F=act.force.copy()
    plant.model.uav_M=act.moment.T.copy()
    r.progress,r.rate=prog[-1]
    r.accel=(prog[1,1]-prog[0,1])/.01
    r.advance(-1.,1.)
    team.goal=r.rate
    offset=(t0+2)*100
    sensor.rng.standard_normal((offset,4,2,3))
    for _ in range(offset):
        axial.rng.normal(0,.5,3)
        axial.rng.random(3)
    target=team.nominal(r.progress)*r.rate**2+team.mass*r.path(r.progress,1)*r.accel
    team.last=team.static+(team.P@target).reshape(3,3)
    team.pos=team.rho+team.length*team.last/norm(team.last,axis=1)[:,None]
    history=[]
    reason=''
    try:
        for k in range(2151):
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
            f,torque=act.step(raw,M,.01,clock)
            plant.model.uav_F=f
            plant.model.uav_M=torque.T
            policy.previous_saturation=team.over
            if k%5==0:
                diag=policy.diagnostic_row(t,x,p,raw,f)
                pos=x.reshape(4,13)[1:,:3]
                gap=norm(pos-np.roll(pos,1,axis=0),axis=1).min()
                history.append([t,norm(x[:3]-r.ref[0]),max(diag[5:35:10]),gap,raw.max(),
                    np.degrees(np.arccos(np.clip(1-2*(x[7]**2+x[8]**2),-1,1))),r.rate,*x[:3]-r.ref[0]])
                if gap<=4.5 or history[-1][1]>2.:
                    raise RuntimeError('机距或误差停止')
            for j in range(2):plant.step(k*.01+.005*j,.005)
    except RuntimeError as e:
        reason=str(e)
    h=np.array(history)
    result={'种子':seed,'参数':params,'停止':reason,'时间':t}
    if len(h):
        result.update(误差=h[:,1].max(),绳向=h[:,2].max(),间距=h[:,3].min(),推力=h[:,4].max(),倾角=h[:,5].max())
    print('SCREEN',json.dumps(result,ensure_ascii=False),flush=True)
    return dict(**result,诊断记录=h.tolist())


if __name__=='__main__':
    jobs=json.loads(sys.argv[1])
    initial={i:preload(i) for i in set(j[0] for j in jobs)}
    with get_context('fork').Pool(min(8,len(jobs))) as pool:
        data=pool.map(simulate,jobs,chunksize=1)
    OUT=OUT.parent/'五六周动力余量_20261214'
    (OUT/('失败复查_'+sys.argv[2]+'.json')).write_text(json.dumps(data,ensure_ascii=False),encoding='utf8')
