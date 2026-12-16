"""Causal impulse residual and common-scale correction for taut, spread flight."""
import csv
from collections import deque
import numpy as np
from constrained_allocation import wrench_matrix


class ImpulseCompensation:
    def __init__(self,p,u,settings,delay,dt=.01):
        self.dt=dt
        self.steps=round(settings["积分窗_秒"]/dt)
        self.lag=round(delay/dt)
        if self.steps<2 or self.lag<0 or abs(self.lag*dt-delay)>1e-8:
            raise ValueError("无效的观测时间窗或时延")
        self.buffer=deque(maxlen=self.steps+self.lag+1)
        self.p,self.u=p,u
        self.inverse=np.linalg.pinv(wrench_matrix(np.eye(3),p.rho_vec_list))
        self.max_delta=p.control_constraints["合力变化率上限_牛每秒"]*dt
        self.previous=np.zeros((len(u),3))
        self.limits=np.array([a.maxF for a in u])
        self.cone=np.tan(np.deg2rad(p.control_constraints["合力锥半角_度"]))
        self.use_geometry=settings["绳向前馈"]
        self.rows=[]

    def observe(self,clock,delayed_velocity,packet):
        valid=(packet is not None and packet.frame=="world_force_on_payload" and
               packet.forces.shape==self.previous.shape and abs(packet.timestamp-clock)<1e-6 and
               np.all(packet.valid) and np.isfinite(packet.forces).all())
        if not valid or (self.buffer and abs(clock-self.buffer[-1][0]-self.dt)>1e-6):
            self.buffer.clear()
        if valid:
            self.buffer.append((clock,delayed_velocity.copy(),packet.forces.sum(axis=0)))
        self.ready=len(self.buffer)==self.buffer.maxlen
        self.estimate=np.zeros(3)
        self.clock=clock
        if self.ready:
            # Force sample at k is generated using the preceding held input.
            # Current delayed v corresponds to k-lag. Sum right endpoints.
            dv=self.buffer[-1][1]-self.buffer[self.lag][1]
            forces=np.array([row[2] for row in list(self.buffer)[1:self.steps+1]])
            self.estimate=self.p.mass*(dv/(self.steps*self.dt)+[0,0,self.p.grav])-forces.mean(axis=0)

    def correct(self,base,static):
        # Nominal level pose. The increment has zero moment about the desired COM.
        target=(self.inverse@np.r_[-self.estimate,np.zeros(3)]).reshape(self.previous.shape)
        diff=target-self.previous
        ratio=min(1.,self.max_delta/max(1e-12,np.linalg.norm(diff,axis=1).max()))
        proposed=self.previous+ratio*diff
        hover=static.copy()
        hover[:,2]-=np.array([a.mass*a.grav for a in self.u])
        norm=lambda a:np.linalg.norm(a,axis=1)
        rest=hover/norm(hover)[:,None]
        vectors=hover+proposed
        travel=self.p.cable_length[:,None]*(vectors/np.maximum(norm(vectors)[:,None],1e-9)-rest)
        geometry=np.array([a.mass*(a.Kp@dx) for a,dx in zip(self.u,travel)])
        correction=proposed+geometry if self.use_geometry else proposed
        # Intersection of convex constraints along a single ray. The position
        # term is frozen before scaling. Never claim the baseline is feasible
        # when it already violates a limit.
        def admissible(s):
            f=base+s*correction
            return (np.all(norm(f)<=self.limits) and np.all(f[:,2]>0)
                    and np.all(norm(f[:,:2])<=self.cone*f[:,2])
                    and np.all(hover[:,2]+s*proposed[:,2]>.5))
        feasible=admissible(0.)
        scale=0.
        if feasible:
            if admissible(1.):scale=1.
            else:
                hi=1.
                for _ in range(18):
                    mid=(scale+hi)/2
                    if admissible(mid):scale=mid
                    else:hi=mid
        self.previous=scale*proposed
        self.rows.append([self.clock,int(self.ready),*self.estimate,ratio,scale,int(feasible),
                          *self.previous.sum(axis=0),*norm(scale*correction)])
        return base+scale*correction

    def save(self,path):
        with path.open('w',encoding='utf-8-sig',newline='') as stream:
            w=csv.writer(stream)
            w.writerow(['物理秒','时间对齐有效','估计外力X牛','估计外力Y牛','估计外力Z牛',
                        '增量比例','共同系数','原请求可行','分配增量X牛','分配增量Y牛','分配增量Z牛',
                        '机1请求修正模牛','机2请求修正模牛','机3请求修正模牛'])
            w.writerows(self.rows)
