"""Causal three-line transport. No simulator, weather API or region in this module."""
import csv
from collections import deque
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation
from constrained_allocation import wrench_matrix
from spread_formation import hover_configuration

DT=.01
norm=np.linalg.norm


def limit(x, bound):
    return x*min(1.,bound/max(norm(x),1e-12))


class Route:
    """Copy only geometric reference samples. The original mission closes over weather."""
    def __init__(self, original, duration):
        self.duration=float(duration)
        if not original.duration<=duration<=300:
            raise ValueError('重定时超界')
        self.factor=duration/original.duration
        self.motion_duration=original.motion_duration*self.factor
        s=np.linspace(0,original.duration,int(np.ceil(duration/.04))+1)
        self.path=CubicSpline(s*self.factor,[original.sample(t)[0] for t in s],bc_type='clamped')
        self.initial_position=self.path(0.)
        self.progress=0.
        self.rate=1.
        self.accel=0.
        self.jerk=0.
        self.times=[]
        self.bounds=np.zeros(3)
        self.advance(-1.,1.)

    def advance(self,t,goal):
        if t>0:
            # Integrate a bounded, critically damped progress servo.
            j=np.clip(.64*(goal-self.rate)-1.6*self.accel,-.10,.10)
            self.jerk=(np.clip(self.accel+j*DT,-.14,.14)-self.accel)/DT
            self.progress=min(self.duration,self.progress+self.rate*DT+.5*self.accel*DT**2+self.jerk*DT**3/6)
            if self.duration-self.progress<1.e-8:
                self.progress=self.duration
            self.rate+=self.accel*DT+.5*self.jerk*DT**2
            self.accel+=self.jerk*DT
        if t>=0:
            self.times.append((self.progress,t))
        x,v,a,b=[self.path(self.progress,k) for k in range(4)]
        r=self.rate
        self.ref=(x,v*r,a*r*r+v*self.accel,b*r**3+3*a*r*self.accel+v*self.jerk)
        self.bounds=np.maximum(self.bounds,norm(self.ref[1:],axis=1))
        if np.any(self.bounds>np.array([9.,2.,2.])+1e-4) or r<=0:
            raise RuntimeError('在线参考越界')

    def sample(self,t):
        return tuple(a.copy() for a in self.ref)

    def report(self,info,done):
        d=dict(info,等速参考时间_秒=self.duration,重定时采样峰值=self.bounds.tolist(),
               参考方法='原路径均匀重定时，在线调速仅根据历史反馈',总任务时间_秒=300.)
        if done:
            s,t=np.asarray(self.times).T
            for key in ('起始爬升结束_秒','下降开始_秒','运动时间_秒'):
                d[key]=float(np.interp(info[key]*self.factor,s,t))
            d['总任务时间_秒']=float(t[-1])
        return d


class Observer:
    """Impulse balance using only synchronized measured states and force samples."""
    def __init__(self,p,window,cartesian=False):
        self.cartesian=cartesian
        self.n=round(window/DT)
        if window not in (.1,.2,.4):
            raise ValueError('观测窗应为0.1、0.2或0.4秒')
        self.history=deque(maxlen=self.n+1)
        self.mass=p.mass
        self.weight=np.array([0.,0.,p.mass*p.grav])
        self.rho=p.rho_vec_list.T.copy()
        a,b,c=p.vehicle_geometry['箱体尺寸_米']
        self.area=np.array([b*c,a*c,a*b])
        self.extra=np.zeros(3)
        self.filtered=np.zeros(3)
        self.previous=-1.
        self.poses={}
        self.loads={}
        self.tension=np.zeros(3)
        self.difference=np.zeros(3)
        self.valid=np.zeros(3,bool)
        self.reasons=('未同步',)*3
        self.direction=np.full((3,3),np.nan)
        self.lead=np.zeros(3)
        self.regression=False
        self.predict=True
        self.slope_memory=None
        self.gap=0
        t=np.arange(self.n+1)*DT
        self.weights=(t-t.mean())/np.sum((t-t.mean())**2)
        self.kernel=np.cumsum(self.weights[::-1])[:-1][::-1]*DT

    def observe(self,clock,stamp,state,packet):
        was_valid=self.valid.copy()
        self.valid=np.zeros(3,bool)
        self.reasons=('未同步或过期',)*3
        self.direction=np.full((3,3),np.nan)
        self.difference.fill(0.)
        self.lead.fill(0.)
        self.raw=self.drag=np.full(3,np.nan)
        self.source=self.received=np.nan
        self.status='未同步或过期'
        if 0<=stamp<=clock and abs(stamp-round(stamp/DT)*DT)<1e-8:
            self.poses[round(stamp/DT)]=state.reshape(4,13).copy()
        if (packet is not None and packet.received_time<=clock and
                abs(packet.source_time-round(packet.source_time/DT)*DT)<1.e-8):
            self.loads[round(packet.source_time/DT)]=packet
        for buf in (self.poses,self.loads):
            for k in list(buf):
                if k*DT<clock-.15-1e-9 or k*DT<=self.previous+1e-9:
                    del buf[k]
        key=max(self.poses.keys() & self.loads.keys(),default=None)
        if key is not None:
            x=self.poses.pop(key)
            data=self.loads.pop(key)
            self.source,self.received=data.source_time,data.received_time
            self.valid=data.valid & np.isfinite(data.tension) & (data.tension>.5)
            R=Rotation.from_quat(x[0,[7,8,9,6]]).as_matrix()
            q=x[1:,:3]-x[0,:3]-self.rho@R.T
            lengths=norm(q,axis=1)
            self.valid &= lengths>1e-6
            self.direction=q/np.maximum(lengths[:,None],1e-6)
            reasons=getattr(data,'reasons',('无效读数',)*3)
            self.reasons=tuple('正常' if ok else ('绳向退化' if lengths[i]<=1e-6 else reasons[i])
                               for i,ok in enumerate(self.valid))
            self.difference=np.where(self.valid & was_valid,data.tension-self.tension,0.)
            self.tension=np.where(self.valid,data.tension,0.)
            if abs(self.source-self.previous-DT)>1e-7:
                self.history.clear()
            self.previous=self.source
            self.status='测力无效'
            self.gap=0 if self.valid.all() else self.gap+1
            if self.valid.all():
                v=x[0,3:6]
                still=-.5*1.225*1.05*(abs(v@R)@self.area)*v
                cable=data.forces if self.cartesian else self.direction*self.tension[:,None]
                self.history.append((v,cable.sum(axis=0),still))
                self.status='窗口积累'
                if len(self.history)>self.n:
                    h=np.array(self.history)
                    self.raw=self.mass*(v-h[0,0])/(DT*self.n)+self.weight-h[1:,1].mean(axis=0)
                    self.drag=h[1:,2].mean(axis=0)
                    if self.regression:
                        # LS slope of measured momentum minus integrated cable impulse.
                        # The same normalized weights apply to the still-air term.
                        self.raw=self.mass*(self.weights@h[:,0])+self.weight-self.kernel@h[1:,1]
                        self.drag=self.kernel@h[1:,2]
                        residual=self.raw-self.drag
                        if self.slope_memory is None:
                            self.slope_memory=residual.copy()
                        tau=.20
                        a=-np.expm1(-DT/tau)
                        self.slope_memory+=a*(residual-self.slope_memory)
                        slope=(residual-self.slope_memory)/(DT/np.expm1(DT/tau))
                        # Extrapolate only coherent changes, not isolated endpoint noise.
                        gate=np.clip((norm(self.slope_memory)-6.)/18.,0.,1.)
                        age=clock-self.source+.5*(self.n-1)*DT
                        if self.predict:
                            self.lead=gate*limit(age*slope,18.)
                    self.filtered+=.15*(self.raw-self.drag+self.lead-self.filtered)
                    # Remove small velocity-difference noise before tilt compensation.
                    target=limit(self.filtered*max(0.,1.-5./max(norm(self.filtered),1e-9)),225.)
                    self.extra+=limit(target-self.extra,2.4)
                    self.status='有效'
                    return
        if key is None:
            self.gap+=1
            self.tension.fill(0.)
        if not self.valid.all():
            self.history.clear()
        self.slope_memory=None
        self.filtered.fill(0.)
        self.extra+=limit(-self.extra,1.8)


class Team:
    def __init__(self,route,p,u,settings):
        self.route=route
        self.duration=300.
        self.group=settings['组']
        self.climb=settings.get('爬升参考限速',None)
        self.last_request=None
        self.steer=np.zeros(3)
        self.filter_time=settings.get('编队滤波_秒',0.)
        self.alpha=settings.get('机位速度滤波系数',.046)
        self.kp,self.kd,self.acc_limit=settings.get('载荷水平反馈',[1.65,.7,.9])
        self.slew=settings.get('姿态前合力变化率',300.)
        self.reduction=settings.get('最大减速比例',.68)
        gains=np.array([self.kp,self.kd,self.acc_limit,self.slew])
        if (not 0<=self.filter_time<=2. or not 0<self.alpha<=1. or
                not 0<=self.reduction<1. or not np.isfinite(gains).all() or min(gains)<0):
            raise ValueError('编队控制参数超界')
        if self.group not in ('A','C','D','E','F','G'):
            raise ValueError('未知实验组，B 应由独立风区预瞄入口运行')
        if self.climb is not None and not 0<self.climb<=5.:
            raise ValueError('爬升参考限速超界')
        self.error=self.tilt=0.
        self.delta=np.zeros(3)
        self.obs=Observer(p,settings['观测窗_秒'],self.group=='G')
        self.obs.regression=bool(settings.get('冲量回归外推',False))
        self.obs.predict=bool(settings.get('启用时延外推',True))
        self.health=[]
        self.trim=np.zeros(3)
        self.damping=None
        if settings.get('差动阻尼') and self.group in ('D','E','G'):
            from cable_damping import CableDamping
            self.damping=CableDamping(p,u,settings['差动阻尼'])
        self.limits=np.array([a.maxF for a in u])
        self.mlimits=np.array([np.diag(a.I)*3. for a in u])
        self.mass=p.mass
        self.rho=p.rho_vec_list.T.copy()
        self.length=np.asarray(p.cable_length).reshape(3,1)
        self.step_limit=p.control_constraints['合力变化率上限_牛每秒']*DT
        self.P=np.linalg.pinv(wrench_matrix(np.eye(3),p.rho_vec_list))[:,:3]
        self.pos,self.static=hover_configuration(p.rho_vec_list,p.cable_length,p.mass,
             [a.mass for a in u],p.vehicle_geometry['名义绳索张开角_度'],p.grav)
        self.static[:,2]-=[a.mass*a.grav for a in u]
        self.last=self.static.copy()
        self.velocity=np.zeros((3,3))
        s=np.linspace(0,route.duration,int(route.duration/.05)+1)
        v=route.path(s,1)
        drag=-.5*1.225*1.05*(abs(v)@self.obs.area)[:,None]*v
        self.nominal=CubicSpline(s,gaussian_filter1d(p.mass*route.path(s,2)-drag,
                          .65/s[1],axis=0,mode='nearest'))
        self.rows=[]
        self.goal=1.
        self.over=False
        self.risk=0.
        self.longitudinal=settings.get("纵向时间常数")
        self.governor=settings.get('协同调速')
        self.tracker=None
        if settings.get('余量控制'):
            from reserve_tracking import ReserveTracking
            self.tracker=ReserveTracking(p,u,self,settings['余量控制'])

    def mu(self,t):
        r=self.route
        target=self.nominal(r.progress)*r.rate**2+self.mass*r.path(r.progress,1)*r.accel
        # Slow force triangle for the fleet. Keep fast swing feedback on
        # the measured velocity channel instead of differentiating gusts.
        # A decaying observer output can still charge the slower formation
        # filter. Disconnect that input until the entire window is healthy.
        fresh=self.obs.status=='有效'
        if self.filter_time:
            target_force=self.obs.extra if fresh else np.zeros(3)
            diff=target_force-self.steer
            weight=-np.expm1(-DT/self.filter_time)
            if self.longitudinal and fresh:
                axis=r.ref[1].copy()
                axis[2]=0
                axis/=max(norm(axis),.1)
                self.steer+=(-np.expm1(-DT/self.longitudinal)-weight)*(axis@diff)*axis
            self.steer+=weight*diff
        else:
            self.steer=self.obs.extra.copy()
        feed=self.steer
        if self.tracker:
            feed=self.steer*self.tracker.cfg.get('前馈',1.)
        demand=self.static+(self.P@(target-feed)).reshape(3,3)
        # Reserve part of each vector slew budget for tension redistribution.
        change=demand-self.last
        self.base=self.last+change*np.minimum(1.,.86*self.step_limit/np.maximum(norm(change,axis=1),1e-9))[:,None]
        if np.min(self.base[:,2])<=0:
            raise RuntimeError('竖向张力不足')
        pos=self.rho+self.length*self.base/norm(self.base,axis=1)[:,None]
        self.velocity+=self.alpha*((pos-self.pos)/DT-self.velocity)
        self.pos=pos
        return self.base

    def offsets(self,t,order=0):
        return (self.pos,self.velocity,np.zeros((3,3)))[order]

    def shared_acceleration(self,pl):
        error=(pl['pos_des']-pl['pos']).ravel()
        vel=(pl['vel_des']-pl['vel']).ravel()
        self.error=norm(error)
        self.tilt=np.arccos(np.clip(pl['rot'][2,2],-1.,1.))
        if self.tracker is not None:self.tracker.payload=pl
        feedback=self.kp*error+self.kd*vel
        feedback[2]=0.
        return limit(feedback,self.acc_limit)

    def refine(self,mixed,qd,w):
        # The native term D*n is constant for fixed direction n. Both force
        # requests are affine in tension increment, including the blend.
        f=np.asarray(mixed)
        if self.tracker is not None:
            f=self.tracker.feedback(self,self.tracker.payload,qd,f)
        mag=norm(self.base,axis=1)
        n=self.base/mag[:,None]
        self.delta=np.zeros(3)
        if self.group in ('D','E','G'):
            from native_inner_force import small_box_least_squares
            slope=w*n+(1-w)*np.array([qd[i]['xixiT']@n[i] for i in range(3)])
            direction_change=self.base-self.last
            room=self.step_limit-norm(direction_change,axis=1)
            lower=np.maximum(-room,.51-mag)
            upper=room.copy()
            aa=np.sum(slope**2,axis=1)
            b=np.sum(f*slope,axis=1)
            disc=b*b+aa*(self.limits**2-np.sum(f*f,axis=1))
            if min(disc)<0:
                raise RuntimeError('三机合力分配超出名义推力预算')
            lower=np.maximum(lower,(-b-np.sqrt(disc))/aa)
            upper=np.minimum(upper,(-b+np.sqrt(disc))/aa)
            if np.any(lower>upper):
                raise RuntimeError('张力变化率与动力预算无交集')
            imbalance=np.eye(3)-np.ones((3,3))/3
            # Decay the output of each failed channel; never reuse its reading.
            self.trim=np.where(self.obs.valid,mag-self.obs.tension,
                               self.trim-np.clip(self.trim,-1.,1.))
            measured=self.trim
            C=np.vstack([n.T,np.cross(self.rho,n).T*.6,np.eye(3),.32*imbalance@np.diag(b/norm(f,axis=1))])
            y=np.r_[np.zeros(6),.12*measured,-.32*imbalance@norm(f,axis=1)]
            d=np.linalg.solve(C.T@C,C.T@y)
            if np.any(d<lower) or np.any(d>upper):
                d,_=small_box_least_squares(C,y,lower,upper)
            self.delta=d
            f=f+slope*d[:,None]
        self.last=self.base+n*self.delta[:,None]
        if np.any(norm(f[:,:2],axis=1)>f[:,2]*np.tan(np.pi/6)):
            raise RuntimeError('请求倾角超过30度')
        # Keep the attitude reference continuous before the geometric inner
        # loop. Convex interpolation preserves the thrust-ball and tilt cone.
        if self.last_request is not None and self.slew:
            change=f-self.last_request
            f=self.last_request+change*np.minimum(1.,(self.slew*DT)/np.maximum(norm(change,axis=1),1e-12))[:,None]
        if self.tracker and self.tracker.cfg.get('力矩预算比例') and self.last_request is not None:
            f=self.tracker.attitude_budget(f,self.last_request,qd,self.mlimits)
        self.last_request=f.copy()
        return f,self.last

    def record(self,t,raw,moments,elapsed):
        o=self.obs
        ratio=max(np.max(raw/self.limits),np.max(abs(moments)/self.mlimits))
        self.over=bool(ratio>1.+1e-9 or min(raw)<0.)
        if self.over:
            raise RuntimeError('原生姿态环请求超预算，推力比 %.4f，力矩比 %.4f' %
                               (max(raw/self.limits),np.max(abs(moments)/self.mlimits)))
        tension=o.tension[o.valid]
        span=np.ptp(tension) if len(tension)>1 else 0.
        # A single packet gap must not look like loss of 160 N.
        fault=float(not o.valid.all()) if t<0 else min(1.,o.gap*DT/.5)
        risk=max((ratio-.90)/.08,(norm(o.extra)-14.)/75.,(self.error-.13)/.32,
                 (self.tilt-.08)/.20,(span-40.)/80.,
                 (np.max(abs(o.difference))-6.)/15.,fault)
        self.risk=max(self.risk*.995,np.clip(risk,0.,1.))
        if self.group in ('E','G'):
            self.goal=1.-self.reduction*self.risk
            if self.climb:
                # Along the whole route, protect climb reserve as top-face
                # projected area dominates drag. No wind-zone boundaries.
                vz=self.route.path(self.route.progress,1)[2]
                self.goal=min(self.goal,self.climb/max(vz,self.climb))
        if self.governor:
            # React to measured residuals and available authority only.
            wind,span_scale,floor=self.governor
            work=max(norm(o.extra)/wind,span/span_scale,(ratio-.87)/.1,
                     (self.error-.04)/.2)
            if o.status=='有效' and norm(o.extra)>4.:
                self.goal=min(self.goal,max(floor,1.-(1.-floor)*work))
        r=self.route
        self.health.append([t,*o.reasons,len(o.history),*o.direction.ravel(),*self.trim,*o.lead,
                            *self.steer,span,fault])
        self.rows.append([t,o.source,o.received,*o.tension,*o.valid.astype(int),o.status,
                          *o.raw,*o.drag,*o.extra,*self.delta,ratio,r.progress,r.rate,self.goal,elapsed])

    def save(self,path):
        with path.with_name('测力闭环诊断.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f)
            w.writerow(['任务时间_秒','通道1','通道2','通道3','连续样本数']+
                [f'估计绳向{i}{axis}' for i in (1,2,3) for axis in 'XYZ']+
                [f'反馈残差{i}_牛' for i in (1,2,3)]+
                [k+a+'_牛' for k in ('时延预测增量','编队扰动补偿') for a in 'XYZ']+
                ['有效张力差_牛','失效风险'])
            w.writerows(self.health)
        head=['任务时间_秒','采样物理时间_秒','接收物理时间_秒','张力1','张力2','张力3',
              '有效1','有效2','有效3','状态']
        head+=[k+a+'_牛' for k in ('外力估计','静风阻力估计','附加补偿依据') for a in 'XYZ']
        head+=['分配增量%d_牛'%i for i in (1,2,3)]
        head+=['最大名义利用率','轨迹进度_秒','进度速率','速率目标','控制耗时_秒']
        with path.open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f)
            w.writerow(head)
            w.writerows(self.rows)
