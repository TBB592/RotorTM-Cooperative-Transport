"""Measured geometry and vertical shortfall supervisor on fixed-clock D."""
from pathlib import Path
import csv
import numpy as np
from blind_transport import norm
from accept_control import PreloadTeam

# Collective support sensitivity, tangent consensus, axial compensation.
OPTIONS={'合力':(2.,1.,1.),'均衡':(1.9,.8,1.12),'缓冲':(1.6,1.,1.08),
         '投影':(2.25,.75,1.),'柔性':(2.1,.55,1.),'竖向':(2.45,1.,1.),'跟踪':(2.2,.85,1.08),'回稳':(2.05,1.,1.),
         '折中':(2.1,.65,1.),'联动':(2.1,.65,1.),'优先':(2.0,.75,1.)}
BANDS={'分层':(.55,.04,1.),'过渡':(.55,.08,.75),'协调':(.6,.05,.85),'渐变':(.6,.08,1.),'保形':(.55,.12,.7)}
OPTIONS.update({k:(2.1,c,1.) for k,(c,_,_) in BANDS.items()})

PRIORITY={'平滑':(.02,.3,1.),'近界':(.025,.35,1.),'守高':(.02,.25,.8),'回拉':(.03,.3,.6)}
OPTIONS.update({k:(2.1,.55,1.) for k in PRIORITY})

# Keep bidirectional support outside the near-level deadband.
LEVEL={'定高':.015,'双向':.025}
OPTIONS.update({'低差':(2.1,.35,1.),'中差':(2.1,.45,1.),'定高':(2.1,.55,1.),'双向':(2.1,.55,1.)})

# For rising horizontal error use a measured time-to-bound signal.
GROW={'前馈':(.25,.02,1.),'外移':(.25,.03,.85),'预警':(.30,.03,1.),'裕度':(.22,.015,1.)}
OPTIONS.update({k:(2.1,.55,1.) for k in GROW})

def shape_risk(q,dq,goal,arms,rot,length):
    # Current measured direction, estimated rate, measured attitude.
    # 40 ms sensing + 50 ms actuator + 200 ms observation.
    ahead=q+.29*dq
    points=arms@rot.T+length*ahead/norm(ahead,axis=1,keepdims=True)
    clearance=norm(points-points[[1,2,0]],axis=1).min()
    risk=max(norm(ahead-goal,axis=1).max()/.10,5.5-clearance)
    return float(np.clip(risk,0.,1.)),float(clearance)

def support(base,axis,correction,active):
    # Minimum norm incremental thrust satisfying the collective vertical demand.
    # Base is virtual. The reserve solver follows after differential feedback.
    return base+axis*(correction*active/(axis@axis))

class Guard(PreloadTeam):
    mode='前导'
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.lift,self.couple,self.ax=OPTIONS[self.version]
        self.base_apply=self.tracker.apply
        self.tracker.apply=self.allocate
        self.journal=[]
        self.total=self.mass+self.tracker.m.sum()

    def recover(self,team,pl,qd,original):
        tr=self.tracker
        self.risk_now,self.clearance=0.,np.nan
        if self.obs.status=='有效':
            dq=-np.stack([qd[i]['xidot'].ravel() for i in range(3)])
            n=self.base/norm(self.base,axis=1,keepdims=True)
            risk,self.clearance=shape_risk(self.obs.direction,dq,n,self.rho,pl['rot'],self.length)
            self.risk_now=risk
            if self.clearance<=4.5:raise RuntimeError('前向估计机距不足')
            factor=self.couple*risk
            # Suppress the velocity feed of a moving virtual cable target.
            original=original-.8*2.*self.vehicle_mass*self.velocity*factor
            err=original[:,:2]-self.base[:,:2]
            # Convex tradeoff between individual corrections and their common mean.
            original[:,:2]-=factor*(err-err.mean(axis=0))
        ans=super().recover(team,pl,qd,original)
        tr.residual*=self.ax
        return ans

    def allocate(self,base):
        tr=self.tracker
        z=tr.body[:,2]
        dz=0.
        if self.obs.status=='有效':
            pl=tr.payload
            e=(pl['pos_des']-pl['pos']).ravel()[2]
            v=(pl['vel_des']-pl['vel']).ravel()[2]
            dz=self.lift*np.clip(self.total*(1.6*e+1.2*v)-self.obs.extra[2],-75.,105.)
        if self.version=='回稳' and dz<0.:
            dz*=.5
        if self.version in ('联动','优先') and self.obs.status=='有效':
            # Reduce extra lift during a horizontal tracking transient only
            # when the measured load has not dropped below the support band.
            horiz=norm((pl['pos_des']-pl['pos']).ravel()[:2])
            fade=np.clip((horiz-.2)/.2,0.,1.)*np.clip((.12-e)/.12,0.,1.)
            dz*=1.-fade
        if self.version in BANDS and self.obs.status=='有效':
            _,band,strength=BANDS[self.version]
            horiz=norm((pl['pos_des']-pl['pos']).ravel()[:2])
            dz*=1.-strength*np.clip((horiz-.2)/.2,0.,1.)*np.clip(1.-e/band,0.,1.)
        if self.version in PRIORITY and self.obs.status=='有效':
            band,onset,strength=PRIORITY[self.version]
            horiz=norm((pl['pos_des']-pl['pos']).ravel()[:2])
            # Protect altitude if below target. Release only supplemental
            # upward correction near the horizontal error limit.
            if dz>0.:
                dz*=1.-strength*np.clip((horiz-onset)/.10,0.,1.)*np.clip(1.-e/band,0.,1.)
        if self.version in LEVEL and self.obs.status=='有效' and dz>0.:
            horiz=norm((pl['pos_des']-pl['pos']).ravel()[:2])
            dz*=1.-np.clip((horiz-.25)/.1,0.,1.)*np.clip(1.-abs(e)/LEVEL[self.version],0.,1.)
        if self.version in GROW and self.obs.status=='有效' and dz>0.:
            trigger,band,gain=GROW[self.version]
            x=(pl['pos_des']-pl['pos']).ravel()[:2]
            vx=(pl['vel_des']-pl['vel']).ravel()[:2]
            horizontal=norm(x)
            # Relieve extra support only while tracking error grows, the
            # load is near reference height, and it is not dropping quickly.
            outward=np.clip((x@vx)/max(.01,horizontal)/.2,0.,1.)
            near=np.clip(1.-abs(e)/band,0.,1.)
            room=np.clip(1.-v/.05,0.,1.)
            dz*=1.-gain*np.clip((horizontal-trigger)/.1,0.,1.)*outward*near*room
        augmented=support(base,z,dz,tr.activation)
        f=self.base_apply(augmented)
        self.journal.append([tr.time,self.risk_now,self.clearance,dz,tr.activation,z@(augmented-base),z@(f-base),*base,*f,*self.cap])
        return f

    def save(self,path):
        super().save(path)
        with path.with_name('联合分配.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f)
            w.writerow('任务秒 风险 预计机距米 支撑需求牛 激活比例 预分配增量牛 最终增量牛 原请求1 原请求2 原请求3 分配1 分配2 分配3 预算1 预算2 预算3'.split())
            w.writerows(self.journal)
def choose(name):
    class Candidate(Guard):version=name
    return Candidate
