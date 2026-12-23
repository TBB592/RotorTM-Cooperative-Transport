"""Blind spatial speed planning, with an online support multiplier."""
import numpy as np
from scipy.interpolate import CubicSpline, PchipInterpolator
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import linprog
from scipy.sparse import diags,vstack
from blind_transport import Route


def schedule(path,duration,az=.025,climb=.8):
    # Along the original spline a = p'' b + p' b'/2, b = (ds/dt)^2.
    s=np.linspace(0,duration,2001)
    h=s[1]
    v=path(s,1)
    high=np.minimum(2.2,4.3/np.maximum(np.linalg.norm(v[:,:2],axis=1),.01))
    high=np.minimum(high,climb/np.maximum(np.abs(v[:,2]),.01))
    high=np.minimum(high,np.sqrt(.86/np.maximum(np.linalg.norm(path(s,3),axis=1),.01))**(2/3))
    m=s[1:]-.5*h
    accel=[]
    for k,lim in enumerate([.54,.45,az]):
        a=path(m,2)[:,k]*.5/lim
        b=path(m,1)[:,k]*.5/(h*lim)
        accel.append(diags([a-b,a+b],[0,1],shape=(len(s)-1,len(s))))
    accel.append(diags([-1.,1.],[0,1],shape=(len(s)-1,len(s)))/(.52*h))
    M=vstack(accel)
    sol=linprog(-np.ones(len(s)),A_ub=vstack([M,-M]),b_ub=np.ones(2*M.shape[0]),
                bounds=np.column_stack([np.full(len(s),.0001),high**2]),method='highs')
    if not sol.success:raise RuntimeError(sol.message)
    rate=np.sqrt(sol.x)
    t=np.r_[0.,np.cumsum(2*h/(rate[:-1]+rate[1:]))]
    time=np.linspace(0,t[-1],int(t[-1]/.02)+1)
    dt=time[1]
    time_rate=gaussian_filter1d(np.interp(time,t,rate),.72/dt,mode='nearest')
    prog=np.r_[0.,np.cumsum(.5*dt*(time_rate[1:]+time_rate[:-1]))]
    prog*=duration/prog[-1]
    return CubicSpline(time,prog),t[-1]


class SupportClock(Route):
    def __init__(self,original,duration):
        # Build the same position-only path as Route, without any flow data.
        self.ready=False
        super().__init__(original,duration)
        self.mapping,self.end=schedule(self.path,self.duration)
        self.s=0.
        self.ready=True
        self.advance(-1.,1.)

    def advance(self,t,goal):
        if not self.ready:return super().advance(t,goal)
        if t>0:
            j=np.clip(.64*(goal-self.rate)-1.6*self.accel,-.085,.085)
            self.jerk=(np.clip(self.accel+.01*j,-.12,.12)-self.accel)*100
            self.s=min(self.end,self.s+.01*self.rate+.00005*self.accel+self.jerk*1e-6/6)
            if self.end-self.s<1e-8:self.s=self.end
            self.rate+=.01*self.accel+.00005*self.jerk
            self.accel+=.01*self.jerk
        p,b,c,d=[float(self.mapping(self.s,k)) for k in range(4)]
        self.progress=min(self.duration,max(0.,p)) if self.s<self.end else self.duration
        if t>=0:self.times.append((self.progress,t))
        v=b*self.rate
        a=c*self.rate**2+b*self.accel
        j=d*self.rate**3+3*c*self.rate*self.accel+b*self.jerk
        x,u,w,r=[self.path(self.progress,k) for k in range(4)]
        self.ref=(x,u*v,w*v*v+u*a,r*v**3+3*w*v*a+u*j)
        self.bounds=np.maximum(self.bounds,np.linalg.norm(self.ref[1:],axis=1))
        if np.any(self.bounds>np.array([9.,2.,2.])+1e-4) or v<=0:raise RuntimeError('动力时钟越界')

    def report(self,info,done):
        return dict(super().report(info,done),参考方法='原位置样条、离线垂直加速度包络与在线动力调速',包络参考时间_秒=self.end)
