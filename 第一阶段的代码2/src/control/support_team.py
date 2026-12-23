"""E15. Constrained common support under indistinguishable saturation thresholds."""
import time
import csv
import numpy as np
from scipy.spatial.transform import Rotation
from support_core import gains, initial, core
from blind_transport import Team

OPTIONS=[51.,1.,85.,135.,750.,.28,.7,.7,2.,.32,23.,50.]


class SupportTeam:
    group='E'
    tracker=damping=None
    goal=1.
    over=False

    def __init__(self,route,p,u,settings):
        self.route=route
        self.obs=self
        self.rows=[]
        self.health=[]
        self.audit=[]
        self.rho=np.ascontiguousarray(p.rho_vec_list.T)
        self.limits=np.array([a.maxF for a in u])
        self.mlimits=np.array([np.diag(a.I)*3. for a in u])
        if (not np.allclose(self.limits,931.95) or p.mass!=45 or
                not all(a.mass==65 for a in u) or not np.allclose(p.cable_length,5.)):
            raise ValueError('只适用于冻结的三机参数')
        self.cap=.85*self.limits.min()-.0575
        self.opts=np.array(OPTIONS)
        self.K,self.plane=gains(self.opts,self.rho)
        self.mem=initial(self.rho)
        # Compile on throwaway buffers. No first-cycle compilation cost.
        core(np.arange(12.).reshape(4,3),np.zeros((8,3)),np.repeat(np.eye(3)[None],4,axis=0),
             self.rho,np.zeros(3),np.zeros(9),self.mem.copy(),self.K,self.plane,self.opts,self.cap)
        self.count=0

    def observe(self,clock,stamp,state,packet):
        self.age=clock-stamp
        if not 0<=self.age<=.04000001:
            raise ValueError('不同步位姿')
        self.packet=packet
        if packet is None:
            if clock>=.04:raise ValueError('测力包缺失')
            self.meas=np.full(3,147.15/np.cos(np.deg2rad(25.)))
        elif (packet.received_time>clock or abs(packet.source_time-stamp)>1e-8
              or not packet.valid.all() or not np.isfinite(packet.tension).all()):
            raise ValueError('本试验只支持同步的健康测力，停止并保留记录')
        else:
            self.meas=packet.tension.copy()
            self.count+=1

    def record(self,t,raw,moments,elapsed):
        start=time.perf_counter()
        ratio=max(max(raw/self.limits),np.max(abs(moments)/self.mlimits))
        self.over=bool(ratio>1.+1e-9 or min(raw)<0. or max(raw)>self.cap+1e-8)
        o=self.packet
        r=self.route
        nan=np.full(3,np.nan)
        self.health.append([t,*(('等待',)*3 if o is None else o.reasons),self.count,
                            *self.direction.ravel(),*nan,*nan,*nan,np.ptp(self.meas),int(o is None)])
        self.audit.append([t,self.common,self.remaining,self.wind,*raw,*self.delta,r.rate,self.goal])
        self.rows.append([t,o.source_time if o else np.nan,o.received_time if o else np.nan,
                          *(o.tension if o else nan),*([int(o is not None)]*3),'正常' if o else '名义初始化',
                          *self.mem[2],*nan,*nan,*self.delta,ratio,r.progress,r.rate,self.goal,elapsed])
        self.rows[-1][-1]+=time.perf_counter()-start
        if self.over:raise RuntimeError('预算校验未通过，在执行前停止')

    def save(self,path):
        Team.save(self,path)
        with path.with_name('竖直支撑.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f)
            w.writerow('任务时间,平均竖直需求,总支撑余量,水平外扰估计,请求1,请求2,请求3,差动1,差动2,差动3,速率,目标'.split(','))
            w.writerows(self.audit)


def command(policy,feedback,mission,t,step,force_packet=None):
    start=time.perf_counter()
    team=policy.preview
    s=feedback.reshape(4,13)
    R=Rotation.from_quat(s[:,[7,8,9,6]]).as_matrix().copy()
    v=np.empty((8,3))
    v[:4]=s[:,3:6]
    v[4:]=np.einsum('ijk,ik->ij',R,s[:,10:13])
    R[0]=Rotation.from_rotvec(team.age*v[4]).as_matrix()@R[0]
    x=s[:,:3]+team.age*v[:4]
    policy.last_feedback=feedback.copy()
    policy.last_feedback[:3]=x[0]
    d=x[1:]-x[0]-team.rho@R[0].T
    team.direction=d/np.linalg.norm(d,axis=1)[:,None]
    if step==0:team.mem[0]=v[0]
    raw,F,mu,common,gap,wind=core(x,v,R,team.rho,team.meas,np.concatenate(mission.ref[:3]),
                                 team.mem,team.K,team.plane,team.opts,team.cap)
    team.common,team.remaining,team.wind=common,gap,wind
    team.delta=raw*R[1:,2,2]-common
    team.goal=1.-team.opts[9]*min(1.,max(0.,(wind-team.opts[10])/team.opts[11]))
    policy.last_mu=mu
    policy.last_rotations=[]
    moments=np.empty((3,3))
    zero=np.zeros((3,1))
    for i in range(3):
        z=F[i]/np.linalg.norm(F[i])
        u=np.array([z[2],0.,-z[0]])
        u/=np.linalg.norm(u)
        desired=np.stack((u,np.cross(z,u),z),axis=1)
        policy.last_rotations.append(desired)
        qd=dict(rot=R[i+1],rot_des=desired,omega=s[i+1,10:13,None],omega_des=zero)
        moments[i]=policy.controllers[i].quadrotor_attitude_controller(qd,policy.u[i]).ravel()
    elapsed=time.perf_counter()-start
    policy.cpu.append(elapsed)
    policy.cpu_records.append([t,elapsed])
    return raw,moments
