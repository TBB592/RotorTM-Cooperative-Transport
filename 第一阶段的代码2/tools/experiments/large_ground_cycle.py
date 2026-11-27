"""Independent ground-to-ground contact experiment using the project heavy proxy."""
import argparse
import csv
import json
from hashlib import sha256
from pathlib import Path
import sys
import time
from xml.etree import ElementTree as X

import numpy as np
from scipy.spatial.transform import Rotation

CODE=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(CODE))
import project_paths
from literature_basis import SOURCE
for package in ('rotor_tm_utils','rotor_tm_control'):
    sys.path.insert(0,str(SOURCE/package/'src'))
from synchronous_transport import load_parameters
from data_paths import new_run_directory
from corridor_environment import minimum_center_distance

PROFILE=CODE/'参数设置'/'重载张开队形研究配置'/'profile.json'
DT=.002
CONTROLLER_DT=.01
DEVELOPMENT_DISTANCE=6.
NAMES=('payload','uav1','uav2','uav3')
PHASES=('地面静置','原地上升','平移运输','箱体着地','三机下降','触地降推力','地面静止')

class Motion:
    """Rest-to-rest seventh-order reference; never assigns a simulated state."""
    def __init__(self,start,target,duration):
        self.start=np.asarray(start,float)
        self.delta=np.asarray(target,float)-self.start
        self.duration=float(duration)
    def sample(self,t):
        T=self.duration
        if t<=0:
            return self.start.copy(),np.zeros_like(self.start),np.zeros_like(self.start)
        if t>=T:
            return self.start+self.delta,np.zeros_like(self.start),np.zeros_like(self.start)
        u=t/T
        s=u**4*(35-84*u+70*u*u-20*u**3)
        ds=140*u**3*(1-u)**3/T
        dds=420*u**2*(1-u)**2*(1-2*u)/T**2
        return self.start+self.delta*s,self.delta*ds,self.delta*dds

class HoldGate:
    def __init__(self,required):
        self.required=required
        self.count=0
    def update(self,condition):
        self.count=self.count+1 if np.all(condition) else 0
        return self.count>=self.required

def vec(values):
    return ' '.join(str(float(v)) for v in values)

def build_xml(payload,aircraft,box_dim,body_dim,launch,contact):
    document=X.Element('mujoco',model='Large cooperative ground cycle')
    X.SubElement(document,'option',timestep=str(DT),gravity=f'0 0 {-payload.grav}',
                 integrator='implicitfast',iterations='60')
    world=X.SubElement(document,'worldbody')
    X.SubElement(world,'geom',name='ground',type='plane',size='16 16 .1',
                 pos='3 0 0',rgba='.44 .50 .52 1',friction='.7 .005 .0001',
                 contype='1' if contact else '0',conaffinity='1' if contact else '0')
    routes=X.SubElement(document,'tendon')
    start=np.vstack(([0.,0.,box_dim[2]/2.],launch))
    for i,(name,p) in enumerate(zip(NAMES,[payload,*aircraft])):
        body=X.SubElement(world,'body',name=name,pos=vec(start[i]))
        X.SubElement(body,'freejoint',name=name)
        I=p.I
        full=[I[0,0],I[1,1],I[2,2],I[0,1],I[0,2],I[1,2]]
        X.SubElement(body,'inertial',mass=str(p.mass),fullinertia=vec(full),pos='0 0 0')
        X.SubElement(body,'geom',name=name,type='box',size=vec((box_dim if i==0 else body_dim)/2),
                     rgba='.92 .51 .20 1' if i==0 else '.19 .54 .79 1',
                     friction='.7 .005 .0001')
        if i:
            X.SubElement(body,'site',name=f'drone_end{i}',pos='0 0 0',size='.025')
        else:
            for j,anchor in enumerate(payload.rho_vec_list.T,1):
                X.SubElement(body,'site',name=f'load_end{j}',pos=vec(anchor),size='.025')
    for i,length in enumerate(payload.cable_length,1):
        tendon=X.SubElement(routes,'spatial',name=f'cable{i}',limited='true',
                            range=f'0 {length}',width='.028',
                            solreflimit='.012 1',solimplimit='.99 .999 .001')
        X.SubElement(tendon,'site',site=f'load_end{i}')
        X.SubElement(tendon,'site',site=f'drone_end{i}')
    return X.tostring(document,encoding='unicode')

def contact_data(mj,model,data,geom_ids,floor):
    forces=np.zeros(len(geom_ids))
    others=[]
    for i in range(data.ncon):
        contact=data.contact[i]
        if contact.efc_address<0:
            continue
        a,b=int(contact.geom1),int(contact.geom2)
        if floor not in (a,b):
            others.append((a,b))
            continue
        vehicle=b if a==floor else a
        if vehicle not in geom_ids:
            continue
        wrench=np.empty(6)
        mj.mj_contactForce(model,data,i,wrench)
        force_z=float(contact.frame.reshape(3,3).T[2]@wrench[:3])
        forces[geom_ids.index(vehicle)]+=max(0.,force_z if a==floor else -force_z)
    return forces,others

def rope_tensions(mj,data):
    forces=np.zeros(3)
    mask=data.efc_type[:data.nefc]==int(mj.mjtConstraint.mjCNSTR_LIMIT_TENDON)
    np.add.at(forces,data.efc_id[:data.nefc][mask],np.abs(data.efc_force[:data.nefc][mask]))
    return forces

def _position_attitude_controls(craft,pos,velocity_state,rotation,omega,anchors,target,velocity,acceleration,tension,body_moment_factor,horizontal_weight=1.,use_craft_position_gains=False):
    direction=pos-anchors
    length=np.linalg.norm(direction,axis=1)
    if np.any(length<1e-8):
        raise ValueError('反馈中的绳方向不可确定')
    direction/=length[:,None]
    request,moments=[],[]
    factors=np.broadcast_to(np.asarray(body_moment_factor,dtype=float),(len(craft),))
    horizontal=np.broadcast_to(np.asarray(horizontal_weight,dtype=float),(len(craft),))
    for i,p in enumerate(craft):
        R=rotation[i]
        v,w=velocity_state[i],omega[i]
        error_position=target[i]-pos[i]
        error_velocity=velocity[i]-v
        correction_p=p.Kp@error_position if use_craft_position_gains else 4.*error_position
        correction_v=p.Kd@error_velocity if use_craft_position_gains else 4.*error_velocity
        desired=p.mass*(acceleration[i]+[0,0,p.grav]+correction_p+correction_v)
        desired+=tension[i]*direction[i]
        desired[:2]*=horizontal[i]
        z=desired/np.linalg.norm(desired)
        x=np.cross([0,1,0],z);x/=np.linalg.norm(x)
        rd=np.column_stack([x,np.cross(z,x),z])
        error=rd.T@R-R.T@rd
        e=.5*np.array([error[2,1],error[0,2],error[1,0]])
        command=float(desired@R[:,2])*factors[i]
        request.append(command)
        moments.append((-p.Kpe@e-p.Kde@w+np.cross(w,p.I@w))*factors[i])
    return np.asarray(request),np.asarray(moments)
def controls_from_feedback(states,rho,craft,target,velocity,acceleration,tension,body_moment_factor,horizontal_weight=1.,use_craft_position_gains=False):
    """Ground-stage controller consumes measured poses, not MuJoCo state."""
    attitudes=Rotation.from_quat(states[:,[7,8,9,6]]).as_matrix()
    anchors=states[0,:3]+(attitudes[0]@rho).T
    return _position_attitude_controls(craft,states[1:,:3],states[1:,3:6],attitudes[1:],
                                     states[1:,10:13],anchors,target,velocity,acceleration,
                                     tension,body_moment_factor,horizontal_weight,use_craft_position_gains)

def controls(model,data,body_ids,joints,craft,target,velocity,acceleration,tension,body_moment_factor):
    pos=data.xpos[body_ids[1:]]
    rotation=data.xmat[body_ids[1:]].reshape(-1,3,3)
    motion=np.stack([data.qvel[i:i+6] for i in model.jnt_dofadr[joints[1:]]])
    anchors=data.site_xpos[[model.site(f'load_end{i}').id for i in (1,2,3)]]
    return _position_attitude_controls(craft,pos,motion[:,:3],rotation,motion[:,3:],anchors,
                                     target,velocity,acceleration,tension,body_moment_factor)


def run(mj,contact=True):
    payload,aircraft=load_parameters(PROFILE)
    spec=json.loads(PROFILE.read_text(encoding='utf-8'))
    box=np.asarray(spec['几何']['箱体尺寸_米'])
    body=np.asarray(spec['几何']['无人机展开尺寸_米'])
    limits=np.array([a.maxF for a in aircraft])
    weight=np.array([payload.mass,*[a.mass for a in aircraft]])*payload.grav
    safety=spec['控制约束']
    min_sep=minimum_center_distance(spec['几何']['无人机保守球半径_米'],safety)
    # Ground stands use 4 m from payload center, which leaves clearance for
    # full body boxes at the configured 120-degree sling attachment directions.
    radials=payload.rho_vec_list[:2].T.copy();radials/=np.linalg.norm(radials,axis=1)[:,None]
    floor=np.column_stack((4.*radials,np.full(3,body[2]/2)))
    offset=np.linalg.norm(floor[:,:2]-payload.rho_vec_list[:2].T,axis=1)
    if np.any(offset>=payload.cable_length):
        raise ValueError('起降布置的水平跨度无法接通吊绳')
    connection=box[2]/2+payload.rho_vec_list[2]+np.sqrt(payload.cable_length**2-offset**2)
    lifted=floor.copy();lifted[:,2]=connection+1.
    above_dest=lifted+[DEVELOPMENT_DISTANCE,0.,0.]
    unload=above_dest.copy();unload[:,2]=connection-.45
    floor_dest=floor+[DEVELOPMENT_DISTANCE,0.,-.24]
    xml=build_xml(payload,aircraft,box,body,floor,contact)
    model=mj.MjModel.from_xml_string(xml);data=mj.MjData(model)
    bodies=[model.body(n).id for n in NAMES]
    joints=[model.joint(n).id for n in NAMES]
    geoms=[model.geom(n).id for n in NAMES]
    ground=model.geom('ground').id
    out=new_run_directory(CODE.parent/'数据','大机接触往返' if contact else '大机接触关闭对照')
    (out/'模型.xml').write_text(xml,encoding='utf-8')
    (out/'输入参数.json').write_text(json.dumps({'配置':str(PROFILE),'参数':spec,
        '各机质量_千克':[a.mass for a in aircraft],'载荷质量_千克':payload.mass,
        '绳长_米':payload.cable_length.tolist(),'推力预算_牛':limits.tolist(),
        '机间距门槛_米':min_sep,'航段距离_米':DEVELOPMENT_DISTANCE,
        '接触启用':contact,'物理步_秒':DT,'控制步_秒':CONTROLLER_DT,
        '实验源码SHA256':sha256(Path(__file__).read_bytes()).hexdigest(),
        '边界':'独立平地、全尺寸矩形代理、模拟绳力前馈、聚合推力与力矩，未接原山地场景与有限反馈飞控'},
        ensure_ascii=False,indent=2),encoding='utf-8')
    events={};history=[];snapshots=[];clipped=0;min_distance=np.inf;max_tilts=np.zeros(4)
    max_stretch=0.;feedback_tension=np.zeros(3);phase=0;start=0.;fault=None
    contacts_at=np.full(3,np.nan);ground_gate=HoldGate(60)
    settle_gate=HoldGate(45);air_gate=HoldGate(45);touchdown_gate=HoldGate(35)
    off_ground=np.zeros(3,dtype=bool)
    motions={
        1:Motion(floor,lifted,12.),2:Motion(lifted,above_dest,12.),
        3:Motion(above_dest,unload,9.),4:Motion(unload,floor_dest,12.),
    }
    end_target={0:floor,5:floor_dest,6:floor_dest}
    end_reached=False
    for step in range(7000):
        mj.mj_forward(model,data)
        t=float(data.time)
        force,others=contact_data(mj,model,data,geoms,ground)
        rope=rope_tensions(mj,data)
        pos=data.xpos[bodies].copy()
        velocity=np.array([data.qvel[model.jnt_dofadr[j]:model.jnt_dofadr[j]+3] for j in joints])
        tilts=np.degrees(np.arccos(np.clip(data.xmat[bodies,8],-1,1)))
        max_tilts=np.maximum(max_tilts,tilts)
        separation=min(np.linalg.norm(pos[i]-pos[j]) for i in (1,2,3) for j in range(1,i))
        min_distance=min(min_distance,separation)
        max_stretch=max(max_stretch,float(np.max(data.ten_length-payload.cable_length)))
        local=t-start
        if not np.isfinite(np.r_[pos.ravel(),velocity.ravel(),force,rope]).all():
            fault='仿真状态非有限';break
        if others:
            fault='发生箱体或机体间碰撞';break
        if separation<=min_sep or tilts[0]>safety['载荷倾角限制_度'] or max(tilts[1:])>safety['合力锥半角_度']:
            fault='机间距离或实际倾角超限';break
        if phase==0:
            if ground_gate.update((force>.95*weight)&(np.linalg.norm(velocity,axis=1)<.05)):
                events['初始四体地面承重_秒']=t;phase=1;start=t
            elif local>2.:
                fault='初始地面未实际承重';break
        elif phase==1:
            off_ground|=(force[1:]<.02*weight[1:])&(pos[1:,2]>body[2]/2+.15)
            if local>=motions[1].duration and air_gate.update(np.r_[off_ground,
                    pos[0,2]>box[2]/2+.6,force[0]<.01*weight[0],rope>10.]):
                events['三机离地并吊起箱体_秒']=t;phase=2;start=t
            elif local>motions[1].duration+5.:
                fault='未达到三机离地和箱体吊起条件';break
        elif phase==2:
            if force[0]>.02*weight[0]:
                fault='短距水平运输中载荷碰地';break
            if local>=motions[2].duration:
                if pos[0,0]<DEVELOPMENT_DISTANCE-.35 or pos[0,2]<box[2]/2+.4:
                    fault='实际运输位置或净空未达标';break
                events['短距运输结束_秒']=t;phase=3;start=t
        elif phase==3:
            if force[0]>.02*weight[0] and '箱体首次接触_秒' not in events:
                events['箱体首次接触_秒']=t
            if local>=motions[3].duration and settle_gate.update(
                    np.r_[force[0]>.9*weight[0],rope<2.,np.linalg.norm(velocity[0])<.08]):
                events['箱体稳定承重并松绳_秒']=t;phase=4;start=t
            elif local>motions[3].duration+5.:
                fault='箱体未达到承重和自然松绳条件';break
        elif phase==4:
            touched=force[1:]>.02*weight[1:]
            contacts_at[np.isnan(contacts_at)&touched]=t
            if touchdown_gate.update(touched & (np.linalg.norm(velocity[1:],axis=1)<.18)):
                events['三架机体接触持续成立_秒']=t;phase=5;start=t
            elif local>motions[4].duration+4.:
                fault='未检测到三架机体持续触地';break
        elif phase==5:
            if np.any(force[1:]<.005*weight[1:]):
                fault='降推力阶段失去机体支撑';break
            if local>=1.5:
                events['三机推力归零_秒']=t;phase=6;start=t
        elif local>=1.5:
            end_reached=True
        if phase in motions:
            target,vref,aref=motions[phase].sample(t-start)
        else:
            target=end_target[phase];vref=np.zeros_like(target);aref=np.zeros_like(target)
        # Causal filtering of current simulated tendon force is explicit;
        # this is a controlled mechanics experiment, not an observer benchmark.
        feedback_tension+=(-np.expm1(-CONTROLLER_DT/.12))*(rope-feedback_tension)
        scale=1. if phase in motions else (max(0,1.-(t-start)/1.5) if phase==5 else 0.)
        if scale>0:
            request,torque=controls(model,data,bodies,joints,aircraft,target,vref,aref,feedback_tension,scale)
            applied=np.clip(request,0.,limits)
            clipped+=int(np.any(abs(request-applied)>1e-8))
        else:
            applied=np.zeros(3);torque=np.zeros((3,3))
        history.append([t,phase,*pos.ravel(),*force,*rope,*data.ten_length,*applied,*tilts,separation,
                        *np.linalg.norm(velocity,axis=1)])
        snapshots.append(data.qpos.copy())
        if end_reached:
            break
        for _ in range(round(CONTROLLER_DT/DT)):
            for i,(body_id,joint) in enumerate(zip(bodies[1:],joints[1:])):
                qstart=model.jnt_qposadr[joint]+3
                q=data.qpos[qstart:qstart+4]
                R=Rotation.from_quat(q[[1,2,3,0]]).as_matrix()
                data.xfrc_applied[body_id,:3]=applied[i]*R[:,2]
                data.xfrc_applied[body_id,3:]=R@torque[i]
            mj.mj_step(model,data)
    if not history:
        raise RuntimeError('未形成任何物理记录：'+str(fault))
    h=np.asarray(history)
    cols=['时间_秒','阶段编号']+[f'{n}中心{axis}_米' for n in NAMES for axis in 'XYZ']
    cols += [f'{n}地面支撑_牛' for n in NAMES]+[f'绳{i}张力_牛' for i in (1,2,3)]
    cols += [f'绳{i}端点距离_米' for i in (1,2,3)]+[f'无人机{i}合推力_牛' for i in (1,2,3)]
    cols += [f'{n}倾角_度' for n in NAMES]+['最小机间中心距离_米']+[f'{n}速度_米每秒' for n in NAMES]
    with (out/'接触与运输原始记录.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f);writer.writerow(cols);writer.writerows(history)
    last=h[h[:,0]>=h[-1,0]-1.0]
    accepted={
        '到达最终地面保持':end_reached and fault is None,
        '初始四体真实地面承重':'初始四体地面承重_秒' in events,
        '三机离地和载荷提起':'三机离地并吊起箱体_秒' in events,
        '箱体真实接触并卸载':'箱体稳定承重并松绳_秒' in events,
        '各机有实际接触且推力已归零':bool(np.isfinite(contacts_at).all() and '三机推力归零_秒' in events),
        '末秒四体支撑均达静重的95至105百分比':bool(np.all((last[:,14:18]>=.95*weight)&(last[:,14:18]<=1.05*weight))),
        '末秒无绳力无推力且速度不过0点05':bool(np.all(last[:,18:21]<1e-3) and np.all(abs(last[:,24:27])<1e-3) and np.all(last[:,-4:]<.05)),
        '机间中心距全程合格':bool(min_distance>min_sep),
        '末秒箱体水平位置在目标零点35米内':bool(np.all(np.linalg.norm(last[:,2:4]-[DEVELOPMENT_DISTANCE,0.],axis=1)<=.35)),

        '无聚合推力硬裁剪':clipped==0,
    }
    result={'通过':all(accepted.values()),'各项':accepted,'异常':fault,'状态顺序':dict(enumerate(PHASES)),
            '事件':events,'各机触地时间_秒':[float(v) if np.isfinite(v) else None for v in contacts_at],
            '最小机间中心距离_米':min_distance,'各体峰值倾角_度':max_tilts.tolist(),
            '最大绳长超量_米':max_stretch,'实际载荷终点X_米':float(h[-1,2]),
            '末1秒平均地面反力_牛':last[:,14:18].mean(axis=0).tolist(),
            '末1秒最大绳力_牛':float(last[:,18:21].max()),
            '总推力裁剪周期数':clipped,'样本数':len(h)}
    (out/'结果摘要.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    np.savez_compressed(out/'积分姿态回放.npz',qpos=np.asarray(snapshots),time=h[:,0])
    try:
        write_summary_plot(out,h,events)
    except Exception as exc:
        (out/'图表生成异常.txt').write_text(str(exc),encoding='utf-8')
    return out,result


def write_summary_plot(out, h, events):
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    fig=Figure(figsize=(11,9),layout='constrained')
    FigureCanvasAgg(fig)
    axes=fig.subplots(4,1,sharex=True)
    bodies=['Payload','Aircraft 1','Aircraft 2','Aircraft 3']
    for i,n in enumerate(bodies):
        axes[0].plot(h[:,0],h[:,4+3*i],label=n)
        axes[1].plot(h[:,0],h[:,14+i],label=n)
    for i in range(3):
        axes[2].plot(h[:,0],h[:,18+i],label=f'Cable {i+1}')
        axes[3].plot(h[:,0],h[:,24+i],label=f'Aircraft {i+1}')
    for ax,label in zip(axes,['Centre height (m)','Ground support (N)','Cable tension (N)','Applied thrust (N)']):
        ax.set_ylabel(label)
        ax.grid(alpha=.3)
        ax.legend(loc='upper right',ncols=2)
        for key in ('箱体首次接触_秒','三架机体接触持续成立_秒','三机推力归零_秒'):
            if key in events:
                ax.axvline(events[key],color='.6',linewidth=.8,linestyle=':')
    axes[-1].set_xlabel('Simulation time (s)')
    fig.suptitle('Large-aircraft ground-to-ground contact experiment')
    fig.savefig(out/'实际高度与力记录.png',dpi=120)

def replay(mj, folder):
    from mujoco import viewer
    model=mj.MjModel.from_xml_path(str(folder/'模型.xml'))
    data=mj.MjData(model)
    with np.load(folder/'积分姿态回放.npz') as f:
        qpos=f['qpos'];timing=f['time']
    with viewer.launch_passive(model,data) as window:
        with window.lock():
            window.cam.lookat[:]=[3.,0.,2.5]
            window.cam.distance=19.
        start=time.perf_counter()
        frame=0
        while window.is_running():
            time.sleep(max(0.,start+frame/60-time.perf_counter()))
            elapsed=time.perf_counter()-start
            at=np.clip(np.searchsorted(timing,elapsed,side='right')-1,0,len(timing)-1)
            with window.lock():
                data.qpos[:]=qpos[at]
                data.time=timing[at]
                if at<len(timing)-1:
                    delta=np.zeros(model.nv)
                    mj.mj_differentiatePos(model,delta,timing[at+1]-timing[at],qpos[at],qpos[at+1])
                    mj.mj_integratePos(model,data.qpos,delta,elapsed-timing[at])
            window.sync(state_only=True)
            if elapsed>=timing[-1]:
                break
            frame=max(frame+1,int((time.perf_counter()-start)*60)+1)

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--view',action='store_true')
    parser.add_argument('--disable-contact',action='store_true')
    parser.add_argument('--replay',type=Path,help='回放已经保存的接触实验目录')
    args=parser.parse_args()
    import mujoco as mj
    if args.replay:
        replay(mj,args.replay)
        return 0
    out,result=run(mj,contact=not args.disable_contact)
    print(out,flush=True)
    print(json.dumps(result,ensure_ascii=False),flush=True)
    if args.view:
        replay(mj,out)
    return 0 if result['通过'] else 2

if __name__=='__main__':
    raise SystemExit(main())
