"""Explicit candidate controllers. The preview model is NOT whole-body NMPC."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import numpy as np
from scipy.optimize import minimize


def historical_time_audit(t,p,v):
    t,p,v=map(np.asarray,(t,p,v))
    dp=np.gradient(p,t,axis=0)
    mask=(np.linalg.norm(v,axis=1)>.3)&(np.gradient(t)<.15)
    ratio=np.sum(dp[mask]*v[mask],axis=1)/np.sum(v[mask]**2,axis=1)
    if not len(ratio):return {'有效采样数':0}
    return {'有效采样数':int(len(ratio)), '位置导数与速度比例中位数':float(np.median(ratio)),
            '比例5与95百分位':np.percentile(ratio,[5,95]).tolist(),
            '解释':'理想同一时间基准下接近1；偏离也可能来自采样或状态误差，不能单独认定全部因果'}


class IntegralCorrection:
    def __init__(self,gain=.35,limit=.8):
        self.gain,self.limit=gain,limit
        self.reset()
    def reset(self):self.value=np.zeros(3)
    def command(self,error,dt,enabled=True):
        if enabled:self.value=np.clip(self.value+self.gain*np.asarray(error)*dt,-self.limit,self.limit)
        return self.value.copy()


class CompositeIntegral:
    """Bounded load-translation adaptation inspired by arXiv:1304.6765 Eq.18.

    Errors here are desired minus feedback, opposite to the paper. This is
    an engineering adaptation, not its complete single-quadrotor controller.
    gain [1/s^2], c [1/s], output [m/s^2].
    """
    def __init__(self,gain=1.,c=1.,limit=.8):
        if not np.isfinite([gain,c,limit]).all() or min(gain,c,limit)<=0:
            raise ValueError('复合积分参数必须为有限正数')
        self.gain,self.c,self.limit=gain,c,limit
        self.reset()
    def reset(self):self.value=np.zeros(3)
    def command(self,position_error,velocity_error,dt,enabled=True):
        ep,ev=np.asarray(position_error,float),np.asarray(velocity_error,float)
        if ep.shape!=(3,) or ev.shape!=(3,) or not np.isfinite(np.r_[ep,ev,dt]).all() or dt<=0:
            raise ValueError('复合积分需要有限三维误差及正时间步')
        if enabled:self.value=np.clip(self.value+self.gain*(ev+self.c*ep)*dt,-self.limit,self.limit)
        return self.value.copy()


class DelayedStateFilter:
    """Constant-velocity Kalman filter at measurement time, then known-delay prediction.

    Attitude uses measured past rates and a bounded causal rate derivative. This
    is not a whole-body EKF, nor an estimator of unknown communication latency.
    """
    def __init__(self,dt=.01,delay=.04,local_imu=False,attitude_prediction='constant_acceleration'):
        if attitude_prediction not in ('constant_acceleration','constant_rate'):
            raise ValueError('未知的延迟姿态预测模式')
        self.attitude_prediction=attitude_prediction
        self.dt,self.delay,self.local_imu=dt,delay,local_imu;self.states={};self.previous_rates={}
        self.A=np.eye(6);self.A[:3,3:]=dt*np.eye(3)
        G=np.vstack([.5*dt*dt*np.eye(3),dt*np.eye(3)])
        self.Q=G@G.T
        self.R=np.diag([.005**2]*3+[.02**2]*3)
    def update(self,delayed):
        from scipy.spatial.transform import Rotation
        output=np.asarray(delayed).copy()
        for i in range(len(output)//13):
            s=13*i;z=np.r_[delayed[s:s+3],delayed[s+3:s+6]]
            if i not in self.states:x,P=z.copy(),self.R.copy()
            else:
                x,P=self.states[i];x=self.A@x;P=self.A@P@self.A.T+self.Q
                K=np.linalg.solve((P+self.R).T,P.T).T
                x=x+K@(z-x);P=(np.eye(6)-K)@P
            self.states[i]=(x,P)
            output[s:s+3]=x[:3]+self.delay*x[3:]
            output[s+3:s+6]=x[3:]
            if self.local_imu and i>0:continue
            omega=delayed[s+10:s+13]
            previous=self.previous_rates.get(i,omega)
            alpha=(np.zeros(3) if self.attitude_prediction=='constant_rate'
                   else np.clip((omega-previous)/self.dt,-100,100))
            self.previous_rates[i]=omega.copy()
            q=delayed[s+6:s+10]
            R=Rotation.from_quat(q[[1,2,3,0]])*Rotation.from_rotvec(omega*self.delay+.5*alpha*self.delay**2)
            output[s+6:s+10]=R.as_quat()[[3,0,1,2]]
            output[s+10:s+13]=omega+alpha*self.delay
        return output


class PreviewMPC:
    def __init__(self,N=15,dt=.1,limit=1.5):
        self.N,self.dt,self.limit=N,dt,limit
        A=np.eye(6);A[:3,3:]=dt*np.eye(3)
        B=np.vstack([.5*dt*dt*np.eye(3),dt*np.eye(3)])
        self.Sx=np.vstack([np.linalg.matrix_power(A,k+1) for k in range(N)])
        self.Su=np.zeros((6*N,3*N))
        for k in range(N):
            for j in range(k+1):self.Su[6*k:6*k+6,3*j:3*j+3]=np.linalg.matrix_power(A,k-j)@B
        self.Q=np.tile([12.,12.,18.,4.,4.,6.],N)
        D=np.eye(3*N)
        D[3:,:-3]-=np.eye(3*(N-1))
        self.D=D;self.R=2.;self.Rd=4.
        self.H=self.Su.T@(self.Q[:,None]*self.Su)+self.R*np.eye(3*N)+self.Rd*D.T@D
        self.previous=np.zeros(3);self.warm=np.zeros(3*N)
        self.solve_times=[];self.failures=0
    def command(self,state,references,feedforward=None):
        import time
        tic=time.perf_counter()
        ff=np.zeros((self.N,3)) if feedforward is None else np.asarray(feedforward)
        e=self.Sx@np.asarray(state)-np.asarray(references).reshape(-1)
        d=np.zeros(3*self.N);d[:3]=self.previous
        g=self.Su.T@(self.Q*e)-self.R*ff.reshape(-1)-self.Rd*self.D.T@d
        def fun(u):return .5*u@self.H@u+g@u,self.H@u+g
        sol=minimize(fun,self.warm,jac=True,method='L-BFGS-B',bounds=[(-self.limit,self.limit)]*(3*self.N),
                     options={'maxiter':80,'ftol':1e-10,'gtol':1e-6})
        self.solve_times.append(time.perf_counter()-tic)
        if not sol.success:
            self.failures+=1
            raise RuntimeError('MPC优化失败：'+str(sol.message))
        self.previous=sol.x[:3].copy()
        self.warm=np.r_[sol.x[3:],sol.x[-3:]]
        return self.previous.copy()


if __name__=='__main__':
    import csv,json
    from pathlib import Path
    base=PROJECT_ROOT.parent/'数据'
    findings=[]
    for folder in sorted((base/'运输速度验证').glob('第00*次_*')):
        if not folder.name.startswith(('第0013次','第0017次')):continue
        path=folder/'中文采样数据.csv'
        if not path.exists():continue
        rows=list(csv.DictReader(path.open(encoding='utf-8-sig')))
        t=np.array([float(r['任务时间_秒']) for r in rows])
        p=np.array([[float(r['载荷实际'+a+'_米']) for a in 'XYZ'] for r in rows])
        v=np.array([[float(r['载荷实际速度'+a+'_米每秒']) for a in 'XYZ'] for r in rows])
        findings.append({'实验':folder.name,**historical_time_audit(t,p,v)})
    dst=base/'控制算法对照';dst.mkdir(parents=True,exist_ok=True)
    (dst/'历史时间一致性核查.json').write_text(json.dumps(findings,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(findings,ensure_ascii=False,indent=2))
