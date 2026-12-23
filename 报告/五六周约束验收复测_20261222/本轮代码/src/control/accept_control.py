"""Development-only allocator for fixed-route D. No time, seed, or environment switches."""
import csv
import numpy as np
from equilibrium import EquilibriumTeam
from blind_transport import norm,limit

# Effective correction time, damping, differential/axial support blend.
OPTIONS={'共同':(.85,.0,0.),'阻尼':(.75,.65,0.),'分离':(.75,.65,.65),'切向':(1.,.6,1.)}

class ShapeTeam(EquilibriumTeam):
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.extra_rows=[]
        self.correction=np.zeros(2)
        self.gain_time,self.damping_ratio,self.iso=OPTIONS[self.mode]
        self.vehicle_mass=self.tracker.m.mean()
        self.lever=self.length.mean()
        self.step=self.slew*.01

    def refine(self,mixed,qd,w):
        # Tangential acceleration needed to bring the suspended load under
        # the formation's support, without differentiating noisy tension.
        o=self.obs
        desired=np.zeros(2)
        residual=np.zeros(2)
        if o.status=='有效' and o.valid.all():
            q=o.direction
            dq=-np.array([qd[i]['xidot'].ravel() for i in range(3)])
            weight=np.maximum(o.tension,1.)
            stiffness=weight.sum()/self.lever
            vel=weight@dq[:,:2]/stiffness
            fast=self.nominal(max(0.,self.route.progress-(o.received-o.source)))[:2]-o.extra[:2]
            residual=fast-weight@q[:,:2]
            # The moving equilibrium is referenced to slow allocated force.
            slow=fast-self.base.sum(axis=0)[:2]
            tau=self.gain_time
            gap=(1.-self.damping_ratio)*slow+self.damping_ratio*residual
            pl=self.tracker.payload
            x=(pl['pos']-pl['pos_des']).ravel()[:2]
            v=(pl['vel']-pl['vel_des']).ravel()[:2]
            accel=(gap/stiffness-x)/(tau*tau)-(self.damping_ratio*vel+v)/tau
            gate=np.clip((norm(o.extra)-5.)/25.,0.,1.)
            desired=gate*limit(self.vehicle_mass*accel,145.)
        self.correction+=limit(desired-self.correction,.75*self.step)
        corrected=np.array(mixed,copy=True)
        corrected[:,:2]+=self.correction
        if self.iso:
            # Keep common acceleration separate from differential preloading.
            e=corrected[:,:2]-corrected[:,:2].mean(axis=0)
            d=self.base[:,:2]-self.base[:,:2].mean(axis=0)
            corrected[:,:2]-=self.iso*min(1.,norm(self.correction)/60.)*(e-d)
        self.extra_rows.append([self.route.progress,*residual,*desired,*self.correction])
        return super().refine(corrected,qd,w)

    def save(self,path):
        super().save(path)
        with path.with_name('编队支撑反馈.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f)
            w.writerow(['进度秒','水平缺口X牛','水平缺口Y牛','建议X牛','建议Y牛','编队修正X牛','编队修正Y牛'])
            w.writerows(self.extra_rows)

# Damping derived from the angular response to axial thrust. Mode-specific
# lookahead, differential damping, tracking stiffness and elastic acceleration.
DYNAMIC={'力矩':(1.,1.,.40,0.),'合力':(1.,.85,.45,1.),
         '快速':(.72,.85,.50,1.),'柔性':(.90,.45,.28,1.),'稳态':(1.,.7,.28,0.)}

class MomentTeam(EquilibriumTeam):
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.tau,self.damp,self.cfgmix,self.push=DYNAMIC[self.mode]
        self.cfg=list(self.cfg)
        self.cfg[1]=self.cfgmix
        self.correction=np.zeros(2)
        self.extra_rows=[]
        self.tracker.cfg.update(姿态=[0.,0.],残差=0.)
        self.feedback=self.tracker.feedback
        self.tracker.feedback=self.support

    def support(self,team,pl,qd,original):
        from cable_damping import tension_map
        from scipy.spatial.transform import Rotation
        tr=self.tracker
        f=self.feedback(team,pl,qd,original)
        fresh=self.obs.status=='有效'
        step=np.zeros(2)
        missing=np.zeros(2)
        if fresh:
            a=self.obs
            gain=np.clip((norm(a.extra)-5.)/25.,0.,1.)
            fast=self.nominal(max(0.,self.route.progress-(a.received-a.source)))[:2]-a.extra[:2]
            missing=fast-a.tension@a.direction[:,:2]
            # Line geometry follows changes in the required cable resultant.
            # Damping uses transverse aircraft velocity relative to the payload.
            tau=self.tau
            x=(pl['pos']-pl['pos_des']).ravel()[:2]
            v=(pl['vel']-pl['vel_des']).ravel()[:2]
            err=fast-self.base.sum(axis=0)[:2]
            slope=5./a.tension.sum()
            speed=-slope*a.tension@np.stack([qd[i]['xidot'].ravel()[:2] for i in range(3)])
            move=(.5*(err+missing)*slope-x)/tau**2-(v+.65*speed)/tau
            step=self.push*gain*limit(tr.m.mean()*move,140.)
            J,W=tension_map(tr.q,tr.body,tr.axes@tr.rot.T,tr.mass,tr.rot@tr.inv@tr.rot.T,tr.m.ravel())
            G=(tr.rot@tr.inv@tr.rot.T@W.T@J)[:2]
            theta=Rotation.from_matrix(tr.rot).as_rotvec()[:2]
            omega=(tr.rot@pl['omega'].ravel())[:2]
            # Restrict the allocation to the plane of constant vertical thrust.
            z=tr.body[:,2]
            P=np.eye(3)-np.outer(z,z)/(z@z)
            error=-6.*theta-3.8*omega
            fit=P@G.T@np.linalg.solve(G@P@G.T+1.e-5*np.eye(2),error)
            before=f[:,2]*z+np.sum(f[:,:2]*tr.body[:,:2],axis=1)
            tr.axial=before+(1.-self.damp)*(tr.axial-before)+self.damp*fit
        self.correction+=limit(step-self.correction,self.slew*.006)
        xy=f[:,:2]+self.correction
        radius=np.minimum(f[:,2]*np.tan(np.deg2rad(28.)),np.sqrt((.994*team.limits)**2-f[:,2]**2))
        f[:,:2]=xy*np.minimum(1.,radius/np.maximum(1.e-9,norm(xy,axis=1)))[:,None]
        self.extra_rows.append([self.route.progress,*missing,*step,*self.correction])
        return f

    def save(self,path):
        EquilibriumTeam.save(self,path)
        with path.with_name('编队支撑反馈.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f)
            w.writerow(['进度秒','水平缺口X牛','水平缺口Y牛','建议X牛','建议Y牛','编队修正X牛','编队修正Y牛'])
            w.writerows(self.extra_rows)

# Use nominal power to preload the null space before a disturbance arrives.
# Candidate requests pass through the existing target slew and inner checks.
PRELOAD={'储备低':(.5,False,False),'储备中':(.85,False,False),'储备高':(1.25,False,False),
         '重算':(.85,True,False),'重算阻尼':(.85,True,True)}
RECOVERY={'几何':(.85,.28,0.),'持续':(.85,.55,0.),'平滑':(.85,.8,400.),
          '高张':(1.15,.55,0.),'高平':(1.15,.8,400.),'中平':(.95,.8,400.),'抑摆':(.95,.7,650.),'强阻':(.85,.75,850.),'前导':(.95,.8,400.)}
PRELOAD.update({k:(v[0],True,True) for k,v in RECOVERY.items()})

class PreloadTeam(ShapeTeam):
    def __init__(self,route,p,u,settings):
        from reserve_tracking import tangent_gain
        EquilibriumTeam.__init__(self,route,p,u,settings)
        self.preload,recalc,self.use_push=PRELOAD[self.mode]
        self.cfg=list(self.cfg)
        self.cfg[0]=0.
        self.correction=np.zeros(2)
        self.extra_rows=[]
        self.gain_time,self.damping_ratio,self.iso=OPTIONS['阻尼']
        self.vehicle_mass=self.tracker.m.mean()
        self.lever=self.length.mean()
        self.step=self.slew*.01
        self.share_log=[]
        self.inner_level=0.
        if recalc:
            self.tracker.plane,self.tracker.gain=tangent_gain(p,u,self.static+self.S*self.preload,self.tracker.cfg['尺度'])

        self.activity=0.
        if self.mode in RECOVERY:
            _,self.mix,self.diffcost=RECOVERY[self.mode]
            if self.mode=='前导':self.gain_time=.66
            self.track=self.tracker.feedback
            self.tracker.feedback=self.recover
            if self.diffcost:
                _,self.rateK=tangent_gain(p,u,self.static+self.S*self.preload,
                                          list(self.tracker.cfg['尺度'])+[self.diffcost])

    def recover(self,team,pl,qd,original):
        # Keep the differential stabilizer active as long as the measured
        # directions differ from target, even after the load disturbance abates.
        tr=self.tracker
        if self.obs.status=='有效':
            q=self.obs.direction
            n=self.base/norm(self.base,axis=1,keepdims=True)
            deviation=norm(q-n,axis=1).max()
            use=np.clip((deviation-.018)/.055,0.,1.)
            self.activity=max(use,tr.cfg['混合']/.28,self.activity*.996)
        else:self.activity=0.
        tr.cfg['混合']=self.mix*self.activity
        tr.activation=max(tr.activation,self.activity)
        f=self.track(team,pl,qd,original)
        if self.diffcost and self.activity>0.:
            old=tr.gain
            support=tr.axial
            tr.gain=self.rateK
            f=self.track(team,pl,qd,original)
            tr.axial=support
            tr.gain=old
        return f

    def mu(self,t):
        from equilibrium import feasible_gain
        old=self.static
        acc=self.route.ref[2]
        nominal=old+(self.P@(self.mass*acc-self.steer*self.tracker.cfg['前馈'])).reshape(3,3)
        nominal+=self.tracker.m*(acc+[0,0,self.tracker.g])
        left=feasible_gain(nominal,self.S,self.cap)
        # Keep half the achievable increment available and use only 50%
        # of target slew to deploy the preload.
        target=min(self.preload,.5*left)
        inc=.5*self.step_limit/max(norm(self.S,axis=1))
        self.inner_level=min(left,self.inner_level+np.clip(target-self.inner_level,-inc,inc))
        du=self.inner_level*self.S
        self.static=old+du
        try:
            ans=EquilibriumTeam.mu(self,t)
        finally:self.static=old
        row=self.internal_rows[-1]
        row[1:10]=du.ravel().tolist()
        row[10:16]=(self.W@du.ravel()).tolist()
        row[16:20]=[target,self.inner_level,left,self.inner_level]
        self.share_log.append([self.route.progress,self.inner_level,self.activity,
                               *norm(self.base,axis=1),*self.cap])
        return ans

    def refine(self,mixed,qd,w):
        if self.use_push:return ShapeTeam.refine(self,mixed,qd,w)
        self.extra_rows.append([self.route.progress,0.,0.,0.,0.,0.,0.])
        return EquilibriumTeam.refine(self,mixed,qd,w)

    def save(self,path):
        ShapeTeam.save(self,path)
        with path.with_name('预张与几何反馈.csv').open('w',encoding='utf-8-sig',newline='') as f:
            writer=csv.writer(f)
            writer.writerow(['进度秒','预张比例','上一周期纠偏权重','基础绳力1牛','基础绳力2牛','基础绳力3牛',
                             '控制预算1牛','控制预算2牛','控制预算3牛'])
            writer.writerows(self.share_log)

def choose(name):
    if name=='D':return EquilibriumTeam
    if name in PRELOAD:
        class Loaded(PreloadTeam):
            mode=name
        return Loaded
    if name in DYNAMIC:
        class Mode(MomentTeam):
            mode=name
        return Mode
    if name not in OPTIONS:raise ValueError(name)
    class Candidate(ShapeTeam):
        mode=name
    return Candidate
