"""E14. Separate aircraft impulse from payload angular impulse during a single dropout."""
import csv
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation
from axial_cells import DiagnosedPacket
from blind_transport import DT,norm
from matched_tension import MatchedObserver
from partial_tension import PartialTeam


def slope(n):
    x=DT*(np.arange(n)-(n-1)/2)
    b=x/(x@x)
    return b,DT*np.cumsum(b[::-1])[:-1][::-1]


def axes(q):
    return Rotation.from_quat(q[..., [1,2,3,0]].reshape(-1,4)).as_matrix().reshape(*q.shape[:-1],3,3)


class CellFilter:
    """Detect measurement jitter with the robust scale of second differences."""
    def __init__(self):
        self.values=deque(maxlen=101)
        self.stamp=-2
        self.high=False
        self.scale=0.

    def update(self,p):
        if p is None:return p
        key=round(p.source_time/DT)
        if key!=self.stamp+1 or not p.valid.all() or not np.isfinite(p.tension).all():
            self.values.clear()
        self.stamp=key
        if not p.valid.all() or not np.isfinite(p.tension).all():return p
        self.values.append(p.tension)
        if len(self.values)==101 and key%25==0:
            d=np.diff(np.array(self.values),n=2,axis=0)
            self.scale=float(np.median(abs(d))/(.67449*np.sqrt(6.)))
            self.high=self.scale>(.9 if self.high else 1.3)
        if not self.high or len(self.values)<7:return p
        # Endpoint LS prediction reproduces affine ramps without a group delay.
        y=np.array(list(self.values)[-7:])
        v=y.mean(0)+3*(np.arange(-3.,4.)@y)/28.
        if np.any((v<=.5)|(v>1000.)):return p
        return DiagnosedPacket(p.source_time,p.received_time,v,p.valid,p.reasons)


class ImpulseObserver(MatchedObserver):
    def __init__(self,p,settings):
        super().__init__(p,settings)
        self.filter=CellFilter()
        self.states={}
        self.uav_axes={}
        self.forces={}
        self.b,self.w=slope(41)
        self.g=p.grav
        self.inv=np.linalg.inv(self.I)
        self.diag=[]
        self.health_log=[]
        self.prior=None
        self.prior_key=-2
        self.last_i=-1

    def configure(self,masses,initial):
        self.m=np.array(masses)
        self.thrust=initial.copy()

    def command(self,clock,raw):
        # Source k observes the previously held input k-1. No actuator feedback.
        self.thrust+=np.clip(-np.expm1(-DT/.05)*(raw-self.thrust),-30.,30.)
        self.forces[round(clock/DT)+1]=self.thrust.copy()

    def observe(self,clock,stamp,state,packet):
        x=state.reshape(4,13)
        if 0<=stamp<=clock and abs(stamp-round(stamp/DT)*DT)<1.e-8:
            self.states[round(stamp/DT)]=x.copy()
        self.uav_axes[round(clock/DT)]=x[1:,6:10].copy()
        for bank in (self.states,self.uav_axes,self.forces):
            while bank and next(iter(bank))*DT<clock-.60:bank.pop(next(iter(bank)))
        measured=self.filter.update(packet)
        super().observe(clock,stamp,state,measured)
        if packet is not None:
            self.health_log.append([clock,packet.source_time,*packet.tension,*measured.tension,
                                    self.filter.scale,int(self.filter.high)])

    def estimate(self,key,packet,i):
        keys=range(key-40,key+1)
        if any(k not in self.states or k not in self.uav_axes or k not in self.forces for k in keys):
            return np.nan,np.nan
        if any(k not in self.samples for k in range(key-20,key+1)):return np.nan,np.nan
        other=np.arange(3)!=i
        healthy=np.stack([self.samples[k][other] for k in range(key-20,key+1)])
        if not np.all(np.isfinite(healthy)&(healthy>.5)):return np.nan,np.nan
        x=np.stack([self.states[k] for k in keys])
        quats=np.stack([self.uav_axes[k] for k in keys])
        if not np.isfinite(x).all() or not np.all(norm(quats,axis=2)>1e-8) or not np.all(norm(x[:,0,6:10],axis=1)>1e-8):
            return np.nan,np.nan
        R=axes(x[:,0,6:10])
        z=axes(quats)[:,:,:,2]
        U=np.stack([self.forces[k] for k in keys])
        arms=self.rho@R.transpose(0,2,1)
        diff=x[:,1:,:3]-x[:,0:1,:3]-arms
        lengths=norm(diff,axis=2,keepdims=True)
        if not np.all(lengths>1.e-6):return np.nan,np.nan
        q=diff/lengths
        a=np.cross(arms,q)
        line=a[:,i]
        if np.min(norm(line,axis=1))<.5 or np.min(q[:,i,2])<.35:return np.nan,np.nan
        omega=np.einsum('nij,nj->ni',R,x[:,0,10:13])
        rel=x[:,1:,3:6]-x[:,0:1,3:6]-np.cross(omega[:,None],arms)
        rel-=q*np.sum(q*rel,axis=2,keepdims=True)
        # Fast component of tension from the acceleration-level length constraint.
        inv=R@self.inv@R.transpose(0,2,1)
        W=np.diag(1/self.m)+q@q.transpose(0,2,1)/self.mass+a@inv@a.transpose(0,2,1)
        free=U*np.sum(z*q,axis=2)/self.m+np.sum(rel**2,axis=2)/lengths[:,:,0]
        free-=np.sum(q*np.cross(omega[:,None],np.cross(omega[:,None],arms)),axis=2)
        fast=np.linalg.solve(W,free[...,None])[:,i,0]
        # Independent DC correction from the missing aircraft's vertical impulse.
        # Assume bounded, slowly varying vertical drag. No atmospheric input.
        vertical=q[:,i,2]
        vz=x[:,i+1,5]
        residual=U[1:,i]*.5*(z[:-1,i,2]+z[1:,i,2])-self.m[i]*self.g-fast[1:]*vertical[1:]
        dc=(self.w@residual-self.m[i]*(self.b@vz))/(self.w@vertical[1:])
        vehicle=fast[-1]+dc
        H=np.einsum('nij,nj->ni',R,x[:,0,10:13]@self.I.T)
        known=np.einsum('ni,nij->nj',healthy,a[-21:,other])
        rem=self.kernel_h@H[-21:]-self.weights_m@(known+(fast[-21:]+dc)[:,None]*line[-21:])
        # Rem is the *external* torque estimate, including unmodelled dynamics.
        # Re-test the change against the previous estimate. No oracle subtraction.
        continuous=self.prior_key==key-1 and self.last_i==i
        innovation=norm(rem-self.prior) if continuous else norm(rem)
        self.prior=rem.copy()
        self.prior_key,self.last_i=key,i
        # Low gyro jitter: retain one-step detail. Reject its unexplained DC
        # component only beyond the aircraft impulse uncertainty.
        arm=line[-1]
        d=arm@arm
        instant=arm@((H[-1]-H[-2])/DT-known[-1])/d
        sigma=np.median(abs(np.diff(H,n=2,axis=0)))/(.67449*np.sqrt(6.))
        var=(np.sqrt(2.)*sigma/DT)**2/d
        std_v=self.m[i]*.02*norm(self.b)/(self.w@vertical[1:])
        projected=arm@rem/d
        bias=np.sign(projected)*max(0.,abs(projected)-std_v)
        blend=std_v**2/(std_v**2+var)
        estimate=vehicle+blend*(instant-bias-vehicle)
        self.diag.append([key*DT,i+1,vehicle,instant,blend,*rem,innovation,estimate,dc])
        use=(10.<estimate<1000. and innovation<=self.threshold and np.isfinite(rem).all())
        return (estimate if use else np.nan),innovation


class ImpulseTeam(PartialTeam):
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        if not isinstance(self.obs,ImpulseObserver):raise TypeError('register the paired observer')
        masses=np.array([a.mass for a in u])
        self.obs.configure(masses,norm(self.static+np.outer(masses,[0.,0.,p.grav]),axis=1))

    def record(self,t,raw,moments,elapsed):
        super().record(t,raw,moments,elapsed)
        self.obs.command(t+2.,raw)

    def save(self,path):
        super().save(path)
        for name,header,rows in [
            ('双侧动量','采样时刻,绳号,飞机侧拉力,角动量瞬时拉力,角动量权重,外矩X,外矩Y,外矩Z,力矩创新模,候选拉力,竖向修正',self.obs.diag),
            ('测力预处理','接收时刻,采样时刻,原1,原2,原3,处理1,处理2,处理3,噪声尺度,滤波模式',self.obs.health_log)]:
            with path.with_name(name+'.csv').open('w',encoding='utf-8-sig',newline='') as f:
                w=csv.writer(f)
                w.writerow(header.split(','))
                w.writerows(rows)
