"""Independent vectorized audit of the 100 Hz progress clock and its inputs."""
import numpy as np
from plan_grade_report import table

def same(a,b,eps=1.e-8):
    np.testing.assert_allclose(a,b,atol=eps,rtol=0.,equal_nan=False)

def verify_clock(route,q):
    assert q.ndim==2 and q.shape[1]==24 and np.isfinite(q).all()
    t,s,r,a,j,goal=q[:,:6].T
    same(t,np.arange(len(q))*.01-2.)
    assert 0.<min(r) and max(r)<=1.000001 and min(s)>=0 and max(s)<=route.duration
    assert abs(a).max()<=.140001 and abs(j).max()<=.100001
    same(q[t<=0,1:5],np.tile([0.,1.,0.,0.],(sum(t<=0),1)))
    same(goal[t<0],1.)
    h=.01
    k=np.flatnonzero(t>0)
    old=k-1
    # Reconstruct from previous goal, never use the goal just measured.
    desired=np.clip(.64*(goal[old]-r[old])-1.6*a[old],-.1,.1)
    same(a[k],np.clip(a[old]+h*desired,-.14,.14))
    same(j[k],(a[k]-a[old])/h)
    same(r[k],r[old]+a[old]*h+.5*j[k]*h*h)
    ds=h*r[old]+.5*a[old]*h*h+j[k]*h**3/6
    same(s[k],np.minimum(route.duration,s[old]+ds),1.01e-8)
    assert np.all(s[k]>=s[old])
    assert np.all(s[k][s[old]<route.duration]>s[old][s[old]<route.duration])
    v,acc,jerk=[route.path(s,i) for i in (1,2,3)]
    r,a,j=r[:,None],a[:,None],j[:,None]
    V=v*r
    A=acc*r*r+v*a
    J=jerk*r**3+3*acc*r*a+v*j
    same(q[:,18:21],A)
    same(q[:,21:24],J)
    maxima=np.array([np.linalg.norm(u,axis=1).max() for u in (V,A,J)])
    assert np.all(maxima<=[9.0001,2.0001,2.0001])
    return route.path(s),V,maxima

def verify_risk(q,T,settings):
    # Active transport samples only. Nominal trials require valid scalar load cells.
    assert np.all(q[:,10]==1.) and T.shape==(len(q),3) and np.isfinite(T).all()
    h=settings['趋势周期']
    trend=np.zeros_like(T)
    trend[h:]=(T[h:]-T[:-h])*settings['前推秒']/(h*.01)
    bound=settings['趋势限幅牛']
    spread=np.ptp(T+np.clip(trend,-bound,bound),axis=1)
    same(spread,q[:,11])
    def ramp(x,k):
        low,high=settings[k]
        return np.clip((x-low)/(high-low),0.,1.)
    y=np.column_stack([ramp(x,k) for x,k in (
        (q[:,6],'动力利用率'),(spread,'张力极差牛'),(q[:,7],'位置米'),
        (q[:,8],'箱倾弧度'),(q[:,9],'附加力牛'))])
    same(y,q[:,12:17])
    risk=y.max(axis=1)
    decay=np.exp(-.01/settings['释放秒'])
    for k in range(1,len(risk)):
        risk[k]=max(risk[k],decay*risk[k-1])
    same(risk,q[:,17])
    same(q[:,5],1.-settings['最大减速']*risk)

def audit_progress(case,route,settings,x,fb,command,sensor,moment):
    q=table(case,'在线进度')
    assert len(q)==len(fb)==len(command)==len(sensor)
    X,V,maxima=verify_clock(route,q)
    ix=np.rint((x[:,0]+2.)*100).astype(int)
    same(x[:,0],q[ix,0])
    same(x[:,4:7],X[ix])
    same(x[:,15:18],V[ix])
    same(q[:,[0,1,2,5]],fb[:,[0,6,7,8]])
    same(q[:,6],np.maximum(command[:,2:5].max(axis=1)/931.95,(abs(command[:,5:14])/moment).max(axis=1)))
    vs=table(case,'未知扰动反馈',[3,4,5,16,17,18])
    same(vs[200:,:3],sensor[200:,56:59])
    same(np.linalg.norm(vs[:,3:],axis=1),q[:,9])
    verify_risk(q[200:],sensor[200:,56:59],settings)
    return q,maxima
