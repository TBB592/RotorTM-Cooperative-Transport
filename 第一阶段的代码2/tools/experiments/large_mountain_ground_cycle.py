"""Experimental physical ground-to-ground APF route in one MuJoCo data timeline."""
import argparse
import csv
from copy import copy
from hashlib import sha256
import json
from pathlib import Path
import time
from xml.etree import ElementTree as XML

import numpy as np
from scipy.spatial.transform import Rotation

from large_ground_cycle import (CODE, CONTROLLER_DT, DT, HoldGate, Motion, NAMES,
    PROFILE, build_xml, contact_data, controls_from_feedback, load_parameters, minimum_center_distance,
    new_run_directory, rope_tensions, vec, write_summary_plot)
from mountain_mission import height, make_mountain_mission
from spread_formation import hover_configuration
from synchronous_transport import ControlPolicy
from mountain_feedback import MountainFeedback
from mountain_sensitivity import CASES
from research_experiment import make_actuators

ROUTE=CODE/'参数设置'/'运输任务'/'山地圆柱运输任务.json'
FEEDBACK_CONFIG=CODE/'参数设置'/'大机全程非理想参数.json'
CONDITIONS=('ideal','noise','noise_delay','noise_delay_actuator')
DEFAULT_CONDITION='noise_delay_actuator'
DEFAULT_SEED=6100
SHUTDOWN_DURATION=1.5
SHUTDOWN_PROFILES=('linear','septic')
TAKEOFF_CONTROLLERS=('baseline','actuator_matched','gain_matched','formation_matched','wrench_matched','preview_matched','sync_matched')
PAD_THICKNESS=.12
TARGET_XY_ERROR=.20
NAMES_PHASES=('出发坪承重','三机起飞与吊起','APF 山地运输','箱体下降交付','三机降落','接触降推力','落地静止')

class TouchdownSupportRamp:
    def __init__(self,n,duration,floor):
        if not np.isfinite(duration) or duration<=0 or not 0<floor<1:
            raise ValueError('触地减推时间必须为有限正数，保留比例必须在0和1之间')
        self.duration=duration
        self.floor=floor
        self.first=np.full(n,np.nan)

    def update(self,t,supported,eligible):
        first_touch=np.isnan(self.first)&np.asarray(supported,dtype=bool)&np.asarray(eligible,dtype=bool)
        self.first[first_touch]=t
        return self.factor_at(t)

    def factor_at(self,t):
        progress=np.where(np.isnan(self.first),0.,np.clip((t-self.first)/self.duration,0.,1.))
        return 1.-(1.-self.floor)*progress**2*(3.-2.*progress)


def mountain_world(payload, aircraft, box, body, launch, initial, terminal, env, physics_dt=DT):
    xml=XML.fromstring(build_xml(payload,aircraft,box,body,launch-np.array([0,0,initial]),True))
    xml.find('option').set('timestep', str(physics_dt))
    world=xml.find('worldbody')
    world.remove(world.find("geom[@name='ground']"))
    world.find("body[@name='payload']").set('pos',vec([*env.config['必经点_米'][0][:2],initial+box[2]/2]))
    for k,name in enumerate(NAMES[1:]):
        world.find(f"body[@name='{name}']").set('pos',vec(launch[k]))
    # Both pads are actual primitive collider surfaces. The height field uses
    # the same analytic hill as the geometric screen.
    site=env.config['山顶交付区']
    for name,xy,top,extent in [('launch_pad',env.config['必经点_米'][0][:2],initial,[14.,14.]),
                                 ('summit_pad',site['中心XY_米'],terminal,site['尺寸XY_米'])]:
        XML.SubElement(world,'geom',name=name,type='box',
                       pos=vec([*xy,top-PAD_THICKNESS/2]),size=vec([extent[0]/2,extent[1]/2,PAD_THICKNESS/2]),
                       rgba='.53 .53 .55 1',friction='.7 .005 .0001')
    bounds=env.config['地图范围_米'];x0,y0,_,x1,y1,_=bounds
    nx=int(np.ceil((x1-x0)/2))+1;ny=int(np.ceil((y1-y0)/2))+1
    x,y=np.meshgrid(np.linspace(x0,x1,nx),np.linspace(y1,y0,ny))
    grid=height(np.stack([x,y],axis=-1),env.terrain)
    lo,hi=float(np.min(grid)),float(np.max(grid))
    asset=XML.SubElement(xml,'asset')
    XML.SubElement(asset,'hfield',name='mountain',nrow=str(ny),ncol=str(nx),
                   size=vec([(x1-x0)/2,(y1-y0)/2,hi-lo,2]),
                   elevation=' '.join(format(v,'.7f') for v in grid[::-1].ravel()))
    XML.SubElement(world,'geom',name='terrain',type='hfield',hfield='mountain',
                   pos=vec([(x1+x0)/2,(y1+y0)/2,lo]),rgba='.36 .49 .34 1',
                   friction='.7 .005 .0001')
    for i,(cx,cy,r,z0,z1) in enumerate(env.cylinders,1):
        XML.SubElement(world,'geom',name=f'cylinder{i}',type='cylinder',
                       pos=vec([cx,cy,(z0+z1)/2]),size=vec([r,(z1-z0)/2]),rgba='.64 .39 .19 1')
    return XML.tostring(xml,encoding='unicode')

def state_from_model(model, data, ids, joints):
    rows=[]
    for body_id,joint in zip(ids,joints):
        dof=model.jnt_dofadr[joint]
        # MuJoCo free-joint linear velocity is world-frame, angular is body-frame.
        rows.append(np.r_[data.xpos[body_id],data.qvel[dof:dof+3],data.xquat[body_id],
                          data.qvel[dof+3:dof+6]])
    return np.asarray(rows)

def actuator_matched_craft(craft,tau):
    """Use a repeated small-angle pole for inertia with first-order torque lag."""
    if not np.isfinite(tau) or tau<=0:
        raise ValueError('执行器匹配起飞要求正的有限时间常数')
    pole=1./(3.*tau)
    candidates=[]
    for vehicle in craft:
        candidate=copy(vehicle)
        candidate.Kpe=vehicle.I*(tau*pole**3)
        candidate.Kde=vehicle.I*(3.*tau*pole**2)
        candidates.append(candidate)
    return candidates


def formation_reference(mission,local,hover):
    """Translate the same world-frame offsets used at the end of lift-off."""
    center,velocity,acceleration,_=mission.sample(local)
    return (hover+center,np.broadcast_to(velocity,hover.shape),
            np.broadcast_to(acceleration,hover.shape))


def stop_snapshot(mj,model,data,bodies,states,normal,tensions,tilt,other,phase,failure):
    def finite(value):
        value=np.asarray(value,dtype=float)
        return np.where(np.isfinite(value),value,None).tolist()

    unexpected={frozenset(pair) for pair in other}
    contacts=[]
    for i in range(data.ncon):
        contact=data.contact[i]
        if contact.efc_address<0:
            continue
        ids=(int(contact.geom1),int(contact.geom2))
        wrench=np.zeros(6)
        mj.mj_contactForce(model,data,i,wrench)
        contacts.append({'两侧几何':[model.geom(n).name for n in ids],
                         '非预期接触':frozenset(ids) in unexpected,
                         '接触间隙_米':finite(contact.dist),
                         '接触位置XYZ_米':finite(contact.pos),
                         '接触法向力_牛':finite(wrench[0])})
    body_state={}
    for i,name in enumerate(NAMES):
        state=states[i]
        body_state[name]={'位置XYZ_米':finite(state[:3]),'速度XYZ_米每秒':finite(state[3:6]),
                          '姿态四元数WXYZ':finite(state[6:10]),'机体系角速度XYZ_弧度每秒':finite(state[10:]),
                          '倾角_度':finite(tilt[i]),'平台法向承重_牛':finite(normal[i]),
                          '最近施加的世界系力XYZ_牛':finite(data.xfrc_applied[bodies[i],:3]),
                          '最近施加的世界系力矩XYZ_牛米':finite(data.xfrc_applied[bodies[i],3:])}
    return {'时间_秒':finite(data.time),'停止阶段':NAMES_PHASES[phase],
            '异常':failure,'各体状态':body_state,'绳索张力_牛':finite(tensions),
            '有效物理接触':contacts}


def integrated_run(mj, condition='ideal', seed=0, legacy_touchdown=False, takeoff_controller='baseline',
                   *, stress='nominal', shutdown_profile='linear', pickup_profile='direct', physics_dt=DT):
    sensor_cfg=json.loads(FEEDBACK_CONFIG.read_text(encoding='utf-8'))
    if stress!='nominal' and condition!='noise_delay_actuator':
        raise ValueError('敏感性试验只支持包含执行器的联合工况')
    if shutdown_profile not in SHUTDOWN_PROFILES:
        raise ValueError('未知接触减推曲线')
    # Reuse the trajectory's seventh-order rest-to-rest polynomial. This
    # scales commands only after all three vehicles sustain pad contact.
    shutdown=Motion(np.ones(1),np.zeros(1),SHUTDOWN_DURATION)
    if physics_dt not in (DT,.001):
        raise ValueError('山地物理步只支持 1 或 2 毫秒')
    if pickup_profile not in ('direct','staged'):
        raise ValueError('未知起吊轨迹')
    scenario=CASES[stress]
    route=json.loads(ROUTE.read_text(encoding='utf-8'))
    nominal_tau=sensor_cfg['执行器']['时间常数_秒']
    scenario.configure(route,sensor_cfg,seed)
    load_rng=np.random.default_rng([seed,2])
    nonideal=condition!='ideal'
    with_delay=condition in ('noise_delay','noise_delay_actuator')
    sensor=MountainFeedback(condition='local_imu_delay' if nonideal else 'ideal', seed=seed,
                            dt=CONTROLLER_DT, delay=sensor_cfg['通信时延_秒'] if with_delay else 0.,
                            position_std=sensor_cfg['位置标准差_米'],
                            velocity_std=sensor_cfg['速度标准差_米每秒'],
                            attitude_std_deg=sensor_cfg['姿态标准差_度'],
                            angular_rate_std=sensor_cfg['角速度标准差_弧度每秒'],
                            separate_imu=scenario.imu)
    gate_tau=float(sensor_cfg['阶段速度低通时间常数_秒'])
    if nonideal and (not np.isfinite(gate_tau) or gate_tau<=0):
        raise ValueError('阶段速度低通时间常数必须为有限正数')

    payload,aircraft=load_parameters(PROFILE)
    mission,env=make_mountain_mission(route)
    actual=scenario.plant(payload)
    cfg=json.loads(PROFILE.read_text(encoding='utf-8'))
    if mission.summary().get('山脚绕障算法')!='APF':
        raise ValueError('该候选仅运行当前已明确配置人工势场的任务')
    box=np.asarray(cfg['几何']['箱体尺寸_米'])
    body=np.asarray(cfg['几何']['无人机展开尺寸_米'])
    safety=cfg['控制约束']
    radius=cfg['几何']['无人机保守球半径_米']
    min_separation=minimum_center_distance(radius,safety)
    nominal=np.array([c.maxF for c in aircraft])
    m=np.array([payload.mass,*[c.mass for c in aircraft]])
    weights=m*payload.grav
    actual_weights=weights.copy()
    actual_weights[0]=actual.mass*payload.grav
    start_p=mission.sample(0.)[0]
    end_p=mission.sample(mission.duration)[0]
    # The airport is a 14 x 14 m pad at the launch coordinate. Place its
    # top above the highest terrain within it, avoiding competing contacts.
    sx,sy=np.meshgrid(np.linspace(-7,7,29)+start_p[0],np.linspace(-7,7,29)+start_p[1])
    launch_surface=float(np.max(height(np.stack([sx,sy],axis=-1),env.terrain)))+.02
    summit_surface=float(env.config['山顶交付区']['地面高度_米'])+.02
    hover,hover_force=hover_configuration(payload.rho_vec_list,payload.cable_length,payload.mass,
        [c.mass for c in aircraft],cfg['几何']['名义绳索张开角_度'],payload.grav)

    radials=payload.rho_vec_list[:2].T.copy();radials/=np.linalg.norm(radials,axis=1)[:,None]
    pad_xy=4.*radials
    launch=np.c_[pad_xy+start_p[:2],np.full(3,launch_surface+body[2]/2)]
    land=np.c_[pad_xy+end_p[:2],np.full(3,summit_surface+body[2]/2-.24)]
    dx=np.linalg.norm(pad_xy-payload.rho_vec_list[:2].T,axis=1)
    if np.any(dx>=payload.cable_length):
        raise ValueError('平台地面机位超过绳长')
    unload=land.copy()
    unload[:,2]=summit_surface+box[2]/2+payload.rho_vec_list[2]+np.sqrt(payload.cable_length**2-dx**2)-.45
    xml=mountain_world(actual,aircraft,box,body,launch,launch_surface,summit_surface,env,physics_dt)
    model=mj.MjModel.from_xml_string(xml)
    data=mj.MjData(model)
    bodies=[model.body(n).id for n in NAMES]
    joints=[model.joint(n).id for n in NAMES]
    geoms=[model.geom(n).id for n in NAMES]
    launch_id=model.geom('launch_pad').id
    summit_id=model.geom('summit_pad').id
    actuators=(make_actuators(sensor_cfg['执行器'],payload,aircraft,np.zeros(len(aircraft)))
               if condition=='noise_delay_actuator' else None)
    if takeoff_controller not in TAKEOFF_CONTROLLERS:
        raise ValueError('未知起飞控制器')
    use_wrench=takeoff_controller in ('wrench_matched','sync_matched','preview_matched')
    align_feedback=takeoff_controller in ('sync_matched','preview_matched')
    preview=takeoff_controller=='preview_matched'
    formation=takeoff_controller=='formation_matched' or use_wrench
    use_matched_takeoff=takeoff_controller!='baseline'
    if use_matched_takeoff and actuators is None:
        raise ValueError('执行器匹配起飞要求启用执行器联合工况')
    takeoff_craft=actuator_matched_craft(aircraft,nominal_tau) if use_matched_takeoff else aircraft
    gain_only=takeoff_controller=='gain_matched'
    if formation:
        # Remove vehicle weight from the equilibrium thrust to recover each
        # cable load, including unequal shares for asymmetric attachments.
        cable_force=hover_force.copy()
        cable_force[:,2]-=weights[1:]
        static_tension=np.linalg.norm(cable_force,axis=1)
        if use_wrench:
            from mountain_formation import WrenchFormation
            plan=WrenchFormation(mission,payload,cable_force,nominal_tau)
            craft_mass=np.array([c.mass for c in aircraft])
    else:
        policy=ControlPolicy('spread_integral',payload,takeoff_craft if gain_only else aircraft)
    pickup=Motion(launch,hover+start_p,24.)
    if pickup_profile=='staged':
        from mountain_pickup import StagedPickup
        # Known launch pad and nominal pickup geometry only.
        ground_center=np.r_[start_p[:2],launch_surface+box[2]/2]
        anchors=ground_center+payload.rho_vec_list.T
        pickup=StagedPickup(launch,hover+start_p,anchors,payload.cable_length)
    out=new_run_directory(CODE.parent/'数据','大机山地起降',publish=False)
    (out/'模型.xml').write_text(xml,encoding='utf-8')
    sources=[Path(__file__),Path(__file__).with_name('mountain_sensitivity.py'),
             Path(__file__).with_name('large_ground_cycle.py'),CODE/'src/core/mountain_feedback.py',
             CODE/'src/physics/actuator_dynamics.py',CODE/'src/planning/mountain_mission.py',
             CODE/'src/control/spread_formation.py',CODE/'src/control/constrained_allocation.py']
    if use_wrench:
        sources.append(CODE/'src/control/mountain_formation.py')
    if pickup_profile=='staged':
        sources.append(Path(__file__).with_name('mountain_pickup.py'))
    (out/'输入参数.json').write_text(json.dumps({
        '起吊轨迹':pickup_profile,'起吊参考时长_秒':pickup.duration,
        '起吊分段时刻_秒':pickup.times if pickup_profile=='staged' else None,
        '松紧转换缓冲_米':pickup.clearance if pickup_profile=='staged' else None,
        '停机减推曲线':shutdown_profile,'停机减推时间_秒':SHUTDOWN_DURATION,
        '敏感性工况':stress,'参数对照':scenario.snapshot(payload,actual,nominal_tau),
        '模块SHA256':{p.name:sha256(p.read_bytes()).hexdigest() for p in sources},
        '物理引擎':'MuJoCo '+mj.__version__,'路线快照':mission.summary(),
        '参数快照':cfg,'出发坪表面_米':launch_surface,'山顶坪表面_米':summit_surface,
        '物理步_秒':physics_dt,'控制步_秒':CONTROLLER_DT,'源码SHA256':sha256(Path(__file__).read_bytes()).hexdigest(),
        '反馈参考回移_秒':sensor.delay if align_feedback else 0.,
        '水平前馈预览_秒':plan.sigma if preview else 0.,
        '队形平滑宽度_秒':plan.sigma if use_wrench else None,
        '控制':'合力分配预规划动态张开队形，参考绳力与模拟绳力等权融合' if use_wrench else '全程匹配姿态增益，运输段按固定张开队形跟踪任务参考并等权融合静平衡与模拟绳力' if formation else '空中使用项目原spread_integral，起降使用独立位置与姿态控制并显式补偿模拟绳力',
        '工况':condition,'随机种子':seed,'位置姿态反馈模型':sensor.configuration(),'非理想参数来源':sensor_cfg,
        '起飞控制器':takeoff_controller,'全程匹配增益':formation or gain_only,
        '运输静平衡绳力_牛':static_tension.tolist() if formation else None,
        '起飞机体增益':[{'位置比例':(a.Kp if use_matched_takeoff else 4.*np.eye(3)).tolist(),
                       '速度反馈':(a.Kd if use_matched_takeoff else 4.*np.eye(3)).tolist(),
                       '姿态比例':a.Kpe.tolist(),'角速度反馈':a.Kde.tolist()} for a in takeoff_craft],
        '单机接触渐减':not legacy_touchdown,'接触后渐退水平位置控制':not legacy_touchdown,'执行器实际启用':actuators is not None,'接触与绳力反馈':(
            '接触理想，绳力含3%比例偏差与0.5牛标准差白噪声，下限0牛' if scenario.load_cell
            else '理想仿真传感器代理，按当前控制周期采样'),
        '阶段判据速度处理':'噪声模式采用因果一阶低通，仅用于阶段接管；实际安全监护使用物理状态',
        '边界':'真实接触求解的研究代理；采用聚合推力与力矩，未做实机飞行验证'},
        ensure_ascii=False,indent=2),encoding='utf-8')
    motions={1:pickup,4:Motion(unload,land,15.)}
    gates={0:HoldGate(50),1:HoldGate(60),3:HoldGate(55),4:HoldGate(45)}
    phase,start=0,0.
    rows=[];poses=[];events={};feedback_rows=[]
    filtered_velocity=None;moment_clip=0
    touch=np.full(3,np.nan);depart=np.full(3,np.nan)
    landing_factor=np.ones(len(aircraft))
    landing=TouchdownSupportRamp(len(aircraft),sensor_cfg['触地减推时间_秒'],sensor_cfg['触地减推保留比例'])
    tension_rows=[]
    smooth_tension=np.zeros(3)
    dims=np.vstack([box,*([body]*3)])
    launch_ext=np.array([7.,7.])
    summit_ext=np.asarray(env.config['山顶交付区']['尺寸XY_米'])/2
    smallest_margin=np.full(4,np.inf)
    failure=None;finish=False;thrust_clip=0;min_dist=np.inf;wind_max=0.;wind_distance=0.;wind_prev=None
    max_lift=np.zeros(4);max_tilt=np.zeros(4)
    for step in range(int((mission.duration+120.)/CONTROLLER_DT)):
        mj.mj_forward(model,data)
        t=float(data.time)
        states=state_from_model(model,data,bodies,joints)
        pos=states[:,:3];vel=states[:,3:6];speed=np.linalg.norm(vel,axis=1)
        tensions=rope_tensions(mj,data)
        floor=launch_id if phase<2 else summit_id
        normal,other=contact_data(mj,model,data,geoms,floor)
        distance=min(np.linalg.norm(pos[i]-pos[j]) for i in (1,2,3) for j in range(1,i))
        min_dist=min(min_dist,distance)
        tilt=np.degrees(np.arccos(np.clip(data.xmat[bodies,8],-1,1)))
        max_tilt=np.maximum(max_tilt,tilt)
        max_lift=np.maximum(max_lift,pos[:,2]-np.r_[launch_surface+box[2]/2,launch[:,2]])
        if not np.isfinite(np.r_[states.ravel(),tensions,normal]).all():
            failure='状态、约束力或反力无效';break
        if distance<=min_separation or tilt[0]>safety['载荷倾角限制_度'] or max(tilt[1:])>safety['合力锥半角_度']:
            failure='机间距或实际倾角超限';break
        # Check the rotated horizontal projection of each full body box whenever
        # it actually bears on the active platform. Positive means within edge.
        pad_center=start_p[:2] if phase<2 else end_p[:2]
        pad_extent=launch_ext if phase<2 else summit_ext
        rotated_extent=.5*np.einsum('nij,nj->ni',np.abs(data.xmat[bodies].reshape(4,3,3)[:,:2,:]),dims)
        margin=np.min(pad_extent-np.abs(pos[:,:2]-pad_center)-rotated_extent,axis=1)
        contact_here=normal>.02*weights
        smallest_margin=np.minimum(smallest_margin,np.where(contact_here,margin,np.inf))
        if np.any(contact_here&(margin<0.)):
            failure='实际支撑时机体或箱体投影超过平台边界';break
        if other:
            failure='发生预期平台以外的物理接触：'+str([(model.geom(i).name,model.geom(j).name) for i,j in other]);break
        sensed=scenario.sense(tensions,load_rng)
        packet=sensor.sample(step,states)
        observed=packet.feedback
        observed_pos=observed[:,:3]
        observed_velocity=observed[:,3:6]
        if filtered_velocity is None:
            filtered_velocity=observed_velocity.copy()
        if nonideal:
            filtered_velocity+=(-np.expm1(-CONTROLLER_DT/gate_tau))*(observed_velocity-filtered_velocity)
            gate_speed=np.linalg.norm(filtered_velocity,axis=1)
        else:
            gate_speed=np.linalg.norm(observed_velocity,axis=1)
        if step%5==0:
            feedback_rows.append([t,phase,packet.time,packet.source_time,*packet.imu_time,
                                  *states.ravel(),*packet.measured.ravel(),*observed.ravel(),*gate_speed])

        local=t-start
        if phase==0:
            if gates[0].update((normal>.95*weights)&(gate_speed<.05)):
                events['四体初始承重_秒']=t;phase=1;start=t
            elif local>2.:
                failure='初始接触未建立';break
        elif phase==1:
            leaving=(normal[1:]<.02*weights[1:]) & (pos[1:,2]>launch[:,2]+.15)
            depart[np.isnan(depart)&leaving]=t
            ready=(np.linalg.norm(observed_pos[0]-start_p)<.20 and max(gate_speed)<.10 and min(sensed)>15.
                   and np.all(normal<.01*weights) and np.max(np.linalg.norm(observed_pos[1:]-(hover+start_p),axis=1))<.30)
            if local>=motions[1].duration and gates[1].update(ready):
                events['起飞交接_秒']=t;phase=2;start=t
            elif local>motions[1].duration+6.:
                failure='空中接管要求的闭环机位、悬停速度或绳力未达到';break
        elif phase==2:
            if np.any(normal>.01*weights):
                failure='空中运输发生支持接触';break
            hits=env.collision(states.ravel(),payload,radius,np.linalg.norm(box)/2)
            if hits:
                failure='空中实际包络：'+','.join(hits);break
            if local>=mission.duration:
                if np.linalg.norm(observed_pos[0]-end_p)>.20 or max(gate_speed)>.10 or min(sensed)<=15:
                    failure='抵达山顶但未进入着陆接管状态';break
                events['山顶接管_秒']=t
                motions[3]=Motion(observed_pos[1:].copy(),unload,14.)
                phase=3;start=t
        elif phase==3:
            if normal[0]>.02*weights[0] and '箱体触地_秒' not in events:
                events['箱体触地_秒']=t
            if local>=motions[3].duration and gates[3].update(np.r_[normal[0]>.9*weights[0],sensed<2.,gate_speed[0]<.08]):
                events['箱体承重松绳_秒']=t;phase=4;start=t
            elif local>motions[3].duration+6.:
                failure='山顶箱体无稳定承重或绳力未卸载';break
        elif phase==4:
            supported=normal[1:]>.02*weights[1:]
            touch[np.isnan(touch)&supported]=t
            if not legacy_touchdown:
                supported_height=summit_surface+body[2]/2
                eligible=(np.abs(observed_pos[1:,2]-supported_height)<.12)&(gate_speed[1:]<.18)
                landing_factor=landing.update(t,supported,eligible)
            if gates[4].update(supported & (gate_speed[1:]<.18)):
                events['三机接触持续_秒']=t;phase=5;start=t
            elif local>motions[4].duration+4.:
                failure='三机未得到山顶坪持续支撑';break
        elif phase==5:
            if np.any(normal[1:]<.005*weights[1:]):
                failure='关推力时机体失去支撑';break
            if local>=SHUTDOWN_DURATION:
                events['三机推力归零_秒']=t;phase=6;start=t
        elif local>=1.5:
            finish=True
        local=t-start
        smooth_tension+=(-np.expm1(-CONTROLLER_DT/.12))*(sensed-smooth_tension)
        force_wind=np.zeros(3);moment_wind=np.zeros(3)
        try:
            if phase==2:
                if formation:
                    if use_wrench:
                        target,v,a,nominal_tension=plan.command_sample(
                            mission,local,craft_mass,sensor.delay if align_feedback else None,preview)
                    else:
                        target,v,a=formation_reference(mission,local,hover)
                        nominal_tension=static_tension
                    # Retain part of the cable restoring force instead of
                    # cancelling the entire measured tension variation.
                    request,torque=controls_from_feedback(
                        observed,payload.rho_vec_list,takeoff_craft,target,v,a,
                        .5*(smooth_tension+nominal_tension),1.,use_craft_position_gains=True)
                else:
                    request,torque=policy.command(observed.ravel(),mission,local,round(local/CONTROLLER_DT))
                force_wind,moment_wind=env.wrench(pos[0],local)
                wind_max=max(wind_max,float(np.linalg.norm(force_wind)))
                if np.linalg.norm(force_wind)>1e-9:
                    if wind_prev is not None:
                        wind_distance+=float(np.linalg.norm(pos[0]-wind_prev))
                    wind_prev=pos[0].copy()
                else:
                    wind_prev=None
            elif phase in motions or phase==5:
                target,v,a=motions[phase].sample(local) if phase in motions else (land,np.zeros((3,3)),np.zeros((3,3)))
                scale=1.
                horizontal_weight=1.
                if phase in (4,5):
                    landing_factor=landing.factor_at(t)
                    scale=landing_factor
                    horizontal_weight=(landing_factor-landing.floor)/(1.-landing.floor)
                    if phase==5:
                        factor=(shutdown.sample(local)[0][0] if shutdown_profile=='septic'
                                else max(0.,1.-local/SHUTDOWN_DURATION))
                        scale=scale*factor
                matched_phase=formation or gain_only or (phase==1 and use_matched_takeoff)
                craft=takeoff_craft if matched_phase else aircraft
                request,torque=controls_from_feedback(observed,payload.rho_vec_list,craft,target,v,a,
                    smooth_tension,scale,horizontal_weight=horizontal_weight,use_craft_position_gains=matched_phase)
            else:
                request,torque=np.zeros(3),np.zeros((3,3))
        except (ValueError, RuntimeError, FloatingPointError, np.linalg.LinAlgError) as exc:
            failure=f'飞控计算异常：{exc}'
            break
        if not np.isfinite(np.r_[request,torque.ravel()]).all():
            failure='推力或力矩请求无效';break
        applied=np.clip(request,0,nominal)
        did_clip=bool(np.any(abs(applied-request)>1e-8));thrust_clip+=int(did_clip)
        if actuators is not None:
            moment_clip+=int(np.any(np.abs(torque)>actuators.mlimits+1e-8))
            applied,torque=actuators.step(request,torque,CONTROLLER_DT,t)
        if phase==2 and not formation:
            policy.previous_saturation=did_clip or (actuators is not None and actuators.saturated)
            policy.notify_applied(applied)
        rows.append([t,phase,*pos.ravel(),*normal,*tensions,*data.ten_length,*applied,*tilt,distance,*speed,*force_wind,
                     *np.linalg.norm(pos[1:]-pos[0],axis=1),*margin,*landing_factor])
        if scenario.load_cell:
            tension_rows.append([t,*tensions,*sensed,*smooth_tension])
        poses.append(data.qpos.copy())
        if finish:
            break
        for _ in range(round(CONTROLLER_DT/physics_dt)):
            load_q=data.qpos[3:7]
            load_rot=Rotation.from_quat(load_q[[1,2,3,0]]).as_matrix()
            data.xfrc_applied[bodies[0],:3]=force_wind
            data.xfrc_applied[bodies[0],3:]=load_rot@moment_wind
            for i,(body_id,joint) in enumerate(zip(bodies[1:],joints[1:])):
                qstart=model.jnt_qposadr[joint]+3
                q=data.qpos[qstart:qstart+4]
                rotation=Rotation.from_quat(q[[1,2,3,0]]).as_matrix()
                data.xfrc_applied[body_id,:3]=applied[i]*rotation[:,2]
                data.xfrc_applied[body_id,3:]=rotation@torque[i]
            mj.mj_step(model,data)
    if failure is not None:
        snapshot=stop_snapshot(mj,model,data,bodies,states,normal,tensions,tilt,other,phase,failure)
        (out/'停机瞬间.json').write_text(json.dumps(snapshot,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    if scenario.load_cell:
        with (out/'绳力测量.csv').open('w',encoding='utf-8-sig',newline='') as f:
            writer=csv.writer(f)
            writer.writerow(['时间_秒']+[f'绳{i}{name}_牛' for name in ('真值','测量','滤波') for i in (1,2,3)])
            writer.writerows(tension_rows)
    h=np.asarray(rows)
    columns=['时间_秒','阶段编号']+[f'{n}中心{a}_米' for n in NAMES for a in 'XYZ']
    columns += [f'{n}地面支撑_牛' for n in NAMES]+[f'绳{i}张力_牛' for i in (1,2,3)]
    columns += [f'绳{i}端点距离_米' for i in (1,2,3)]+[f'无人机{i}合推力_牛' for i in (1,2,3)]
    columns += [f'{n}倾角_度' for n in NAMES]+['最小机间中心距离_米']+[f'{n}速度_米每秒' for n in NAMES]
    columns += [f'箱体风载{a}_牛' for a in 'XYZ']
    columns += [f'无人机{i}与箱体的中心距_米' for i in (1,2,3)]+[f'{name}当前平台投影余量_米' for name in NAMES]
    columns += [f'无人机{i}触地减推保留比例' for i in (1,2,3)]
    with (out/'山地连续接触原始记录.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f);writer.writerow(columns);writer.writerows(rows)
    with (out/'飞控反馈采样.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f)
        fields=('世界X_米','世界Y_米','世界Z_米','世界VX_米每秒','世界VY_米每秒','世界VZ_米每秒',
                'qw','qx','qy','qz','机体角速度X_弧度每秒','机体角速度Y_弧度每秒','机体角速度Z_弧度每秒')
        writer.writerow(['物理时间_秒','阶段编号','采样时刻_秒','位置速度来源时刻_秒',
                         *[f'{n}姿态来源时刻_秒' for n in NAMES],
                         *[f'{kind}_{n}_{field}' for kind in ('真值','当前样本','给飞控') for n in NAMES for field in fields],
                         *[f'{n}接管判据速度_米每秒' for n in NAMES]])
        writer.writerows(feedback_rows)
    if actuators is not None:
        actuators.save(out/'执行器请求与实际.csv')
    last=h[h[:,0]>=h[-1,0]-1.] if len(h) else np.empty((0,len(columns)))
    checks={
        '到达最终地面状态':finish and failure is None,
        '四体初始承重':'四体初始承重_秒' in events,
        '三机均单独检测离地':bool(np.isfinite(depart).all()),
        '支撑时四体的几何投影均在平台内':bool(np.isfinite(smallest_margin).all() and np.all(smallest_margin>=0)),

        '空中接管和完成山地路线':all(k in events for k in ('起飞交接_秒','山顶接管_秒')),
        '三机触地归零':'三机推力归零_秒' in events and bool(np.isfinite(touch).all()),
        '末秒地面承接静重':len(last)>0 and bool(np.all((last[:,14:18]>=.95*actual_weights)&(last[:,14:18]<=1.05*actual_weights))),
        '末秒绳力与推力为零且静止':len(last)>0 and bool(np.all(last[:,18:21]<.001) and np.all(abs(last[:,24:27])<.001) and np.all(last[:,32:36]<.05)),
        '末秒箱体距水平目标不超过0.20米':'箱体触地_秒' in events and len(last)>0 and bool(np.all(np.linalg.norm(last[:,2:4]-end_p[:2],axis=1)<=TARGET_XY_ERROR)),
        '无聚合推力硬裁剪':thrust_clip==0,
    }
    if actuators is not None:
        checks['无聚合力矩硬裁剪']=moment_clip==0
    result={'起吊轨迹':pickup_profile,'停机减推曲线':shutdown_profile,
        '末秒实际推力峰值_牛':float(np.max(abs(last[:,24:27]))) if len(last) else None,
        '末秒绳力峰值_牛':float(np.max(last[:,18:21])) if len(last) else None,
        '末秒速度峰值_米每秒':float(np.max(last[:,32:36])) if len(last) else None,
        '敏感性工况':stress,'通过':all(checks.values()),'各项':checks,'异常':failure,'事件':events,
        '工况':condition,'种子':seed,'停止阶段':NAMES_PHASES[phase],'起飞控制器':takeoff_controller,'全程匹配增益':formation or gain_only,
        '聚合力矩硬裁剪周期数':moment_clip if actuators is not None else None,
        '单机接触渐减':not legacy_touchdown,
        '首次确认接触减推_秒':[float(t) if np.isfinite(t) else None for t in landing.first],
        '最低机间中心距_米':None if not np.isfinite(min_dist) else min_dist,
        '各机检测触地时刻_秒':[float(t) if np.isfinite(t) else None for t in touch],
        '各机检测离地时刻_秒':[float(t) if np.isfinite(t) else None for t in depart],
        '各体承重时最小平台边界余量_米':[float(x) if np.isfinite(x) else None for x in smallest_margin],
        '箱体末1秒最大水平误差_米':float(np.max(np.linalg.norm(last[:,2:4]-end_p[:2],axis=1))) if len(last) and '箱体触地_秒' in events else None,
        '合格位置误差门槛_米':TARGET_XY_ERROR,

        '各体峰值倾角_度':max_tilt.tolist(),'各体相对出发峰值升高_米':max_lift.tolist(),
        '末秒平均地面反力_牛':last[:,14:18].mean(axis=0).tolist() if len(last) else None,
        '风区非零外力轨迹长度估计_米':wind_distance,'峰值风力_牛':wind_max,
        '总推力裁剪周期数':thrust_clip,'状态顺序':dict(enumerate(NAMES_PHASES)),
        '任务采样数':len(rows),'最后时间_秒':float(data.time)}
    (out/'结果摘要.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    np.savez_compressed(out/'积分姿态回放.npz',qpos=np.asarray(poses),time=h[:,0] if len(h) else np.array([]))
    if len(h):
        try:
            write_summary_plot(out,h,events)
        except Exception as exc:
            (out/'图表生成异常.txt').write_text(str(exc),encoding='utf-8')
    return out,result

def replay_mountain(mj, folder):
    """Play actual integration poses with a camera attached to the cargo track."""
    from mujoco import viewer
    model=mj.MjModel.from_xml_path(str(folder/'模型.xml'))
    data=mj.MjData(model)
    with np.load(folder/'积分姿态回放.npz') as record:
        poses=record['qpos'];timestamps=record['time']
    if not len(timestamps):
        raise ValueError('这次运行没有可回放的积分姿态')
    submitted=[]
    with viewer.launch_passive(model,data) as window:
        with window.lock():
            window.cam.type=mj.mjtCamera.mjCAMERA_TRACKING
            window.cam.trackbodyid=model.body('payload').id
            window.cam.distance=38.
            window.cam.azimuth=130.
            window.cam.elevation=-22.
        goal=0
        started=time.perf_counter()
        delta=np.empty(model.nv)
        while window.is_running():
            time.sleep(max(0.,started+goal/60-time.perf_counter()))
            outer=time.perf_counter()
            current=min(timestamps[0]+outer-started,timestamps[-1])
            index=int(np.searchsorted(timestamps,current,side='right')-1)
            with window.lock():
                data.qpos[:]=poses[index]
                data.time=current
                if index+1<len(timestamps):
                    mj.mj_differentiatePos(model,delta,timestamps[index+1]-timestamps[index],
                                           poses[index],poses[index+1])
                    mj.mj_integratePos(model,data.qpos,delta,current-timestamps[index])
            window.sync(state_only=True)
            submitted.append(outer)
            if current>=timestamps[-1]:
                break
            goal=max(goal+1,int((time.perf_counter()-started)*60)+1)
    info={'目标提交频率_赫兹':60,'提交帧数':len(submitted),'回放完整':bool(submitted and current>=timestamps[-1]),
          '定义':'真实积分状态插值，只统计发送给查看器的姿态间隔'}
    if len(submitted)>1:
        middle,high=np.percentile(1000*np.diff(submitted),[50,95])
        info.update(间隔中位数_毫秒=float(middle),间隔P95_毫秒=float(high))
    (folder/'回放刷新统计.json').write_text(json.dumps(info,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(info,ensure_ascii=False),flush=True)


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--view',action='store_true')
    ap.add_argument('--replay',type=Path)
    ap.add_argument('--condition',choices=CONDITIONS,default=DEFAULT_CONDITION,help='默认在同一任务中启用测量噪声、时延和执行器响应')
    ap.add_argument('--physics-dt',type=float,choices=(.001,DT),default=DT,
                    help='物理步长（秒），闭环控制周期仍为 10 毫秒')
    ap.add_argument('--pickup-profile',choices=('direct','staged'),default='direct',
                    help='staged 在名义松紧转换段降低起吊速度，原总时长不变')
    ap.add_argument('--shutdown-profile',choices=SHUTDOWN_PROFILES,default='linear',
                    help='三机持续触地后的减推曲线。septic 用七次平滑曲线，减推时长不变')
    ap.add_argument('--stress',choices=CASES,default='nominal',help='只改变所选仿真条件，不修改参数文件')
    ap.add_argument('--seed',type=int,default=DEFAULT_SEED)
    ap.add_argument('--legacy-touchdown',action='store_true',help='复现未采用单机接触渐减的对照')
    ap.add_argument('--takeoff-controller',choices=TAKEOFF_CONTROLLERS,default='baseline',help='actuator_matched 仅匹配起飞，gain_matched 全程匹配增益，formation_matched 跟踪固定张开队形，wrench_matched 跟踪动态张开队形，sync_matched 对齐反馈，preview_matched 再加入水平前馈预览')
    args=ap.parse_args()
    import mujoco as mj
    if args.replay:
        replay_mountain(mj,args.replay)
        return 0
    print(f'开始一次山地起降仿真，工况 {args.condition}/{args.stress}，控制器 {args.takeoff_controller}，随机种子 {args.seed}。记录可回放的实际运动。',flush=True)
    folder,result=integrated_run(mj,args.condition,args.seed,args.legacy_touchdown,
                                 takeoff_controller=args.takeoff_controller,stress=args.stress,
                                 shutdown_profile=args.shutdown_profile,pickup_profile=args.pickup_profile,
                                 physics_dt=args.physics_dt)
    print(folder,flush=True)
    print(json.dumps(result,ensure_ascii=False),flush=True)
    if args.view and result['任务采样数']>0:
        replay_mountain(mj,folder)
    return 0 if result['通过'] else 2

if __name__=='__main__':
    raise SystemExit(main())
