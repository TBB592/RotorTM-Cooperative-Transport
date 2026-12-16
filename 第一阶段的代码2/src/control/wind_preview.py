"""Reference-only gust-zone preview. No realized gust, state, or random seed."""
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d
from constrained_allocation import wrench_matrix
from spread_formation import hover_configuration


class WindPreview:
    def __init__(self,mission,zone,p,u,settings):
        self.feedback=settings.get("载荷水平反馈")
        if self.feedback and (not np.isfinite(list(self.feedback.values())).all() or min(self.feedback.values())<=0):
            raise ValueError("载荷反馈增益和加速度限制应为有限正数")
        self.source=mission
        # Slow cruise and further reduce path progress near the corridor.
        self.entry,self.exit=np.asarray(zone["区域_米"])[:,0]
        self.rate=settings["风区进度比例"]
        self.cruise=settings["巡航进度比例"]
        if not 0<self.rate<=self.cruise<=1:raise ValueError("参考时间比例无效")
        h=.05
        s=np.linspace(0,mission.duration,int(np.ceil(mission.duration/h))+1)
        samples=np.asarray([mission.sample(t) for t in s])
        x=samples[:,0,0]
        gap=np.maximum(self.entry-x,x-self.exit)
        b=np.clip((gap-2.)/20.,0.,1.)
        rate=self.rate+(self.cruise-self.rate)*b**3*(10-15*b+6*b*b)
        # Keep both vertical segments and the planned final hold unchanged.
        info=mission.summary()
        for edge in (info["起始爬升结束_秒"],info["下降开始_秒"]):
            if edge==info["起始爬升结束_秒"]:rate[s<edge]=1.
            else:rate[s>=edge]=1.
        clock=np.r_[0.,np.cumsum(np.diff(s)*.5*(1/rate[:-1]+1/rate[1:]))]
        self.duration=clock[-1]
        self.motion_duration=self.duration-(mission.duration-mission.motion_duration)
        self.initial_position=mission.initial_position.copy()
        self.path=CubicSpline(clock,samples[:,0,:],bc_type='clamped')
        check=np.linspace(0,self.duration,int(self.duration/.01)+2)
        self.bounds=[float(np.linalg.norm(self.path(check,i),axis=1).max()) for i in (1,2,3)]
        if np.any(np.asarray(self.bounds)>np.asarray(info["参考速度加速度jerk上限"])+1e-4):
            raise ValueError("重定时超过原参考限制 "+str(self.bounds))
        # Known region, assumed crosswind only. Never call the gust generator.
        t=np.linspace(0,self.duration,int(np.ceil(self.duration/h))+1)
        xyz=self.path(t)
        lo,hi=np.asarray(zone["区域_米"])
        edge=np.minimum(xyz-lo,hi-xyz).min(axis=1)
        gate=np.clip(edge/zone["过渡距离_米"],0.,1.)
        wind=settings["先验横风_米每秒"]*gate**2*(3.-2.*gate)
        air=-self.path(t,1)
        air[:,1]+=wind
        a,b,c=p.vehicle_geometry["箱体尺寸_米"]
        projected=abs(air)@[b*c,a*c,a*b]
        drag=.5*settings["估计密度"]*settings["估计Cd"]*air*projected[:,None]
        inertial=p.mass*self.path(t,2)
        P=np.linalg.pinv(wrench_matrix(np.eye(3),p.rho_vec_list))
        _,static=hover_configuration(p.rho_vec_list,p.cable_length,p.mass,
            [a.mass for a in u],p.vehicle_geometry["名义绳索张开角_度"],p.grav)
        static[:,2]-=np.array([a.mass*a.grav for a in u])
        # A low-pass spatial forecast of the quasi-static force triangle.
        delta=((inertial-drag)@P[:,:3].T).reshape(-1,len(u),3)
        mu=static+gaussian_filter1d(delta,settings["平滑秒"]/(t[1]-t[0]),axis=0,mode="nearest")
        self.max_rate=float(np.linalg.norm(np.diff(mu,axis=0),axis=2).max()/(t[1]-t[0]))
        direction=mu/np.linalg.norm(mu,axis=2)[:,:,None]
        offsets=p.rho_vec_list.T+direction*p.cable_length[:,None]
        self.offsets=CubicSpline(t,offsets)
        self.mu=CubicSpline(t,mu)
        if self.max_rate>p.control_constraints["合力变化率上限_牛每秒"] or np.any(mu[:,:,2]<=0):
            raise ValueError("先验绳力变化过快或竖向分量非正")

    def shared_acceleration(self,pl):
        if not self.feedback:return np.zeros(3)
        x=(pl["pos_des"]-pl["pos"]).ravel()
        v=(pl["vel_des"]-pl["vel"]).ravel()
        a=self.feedback["位置增益"]*x+self.feedback["速度增益"]*v
        a[2]=0.
        return a*min(1.,self.feedback["上限_米每二次方秒"]/max(np.linalg.norm(a),1e-12))

    def sample(self,t):
        t=np.clip(t,0,self.duration)
        return tuple(self.path(t,i).copy() for i in range(4))

    def summary(self):
        result=self.source.summary().copy()
        result.update(原路径时间_秒=self.source.duration,总任务时间_秒=self.duration,运动时间_秒=self.motion_duration,
                      重定时采样峰值=self.bounds,静态分配峰值变化率=self.max_rate,参考方法="原路径已知风区平滑重定时，参考限制按10ms采样复核")
        result["下降开始_秒"]+=self.duration-self.source.duration
        return result
