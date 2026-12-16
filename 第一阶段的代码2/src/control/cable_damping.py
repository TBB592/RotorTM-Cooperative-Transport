"""Instantaneous taut-cable differential. No plant, wind or route coordinates."""
import csv
import numpy as np


def tension_map(q, z, arms, mass, inverse_inertia, aircraft_mass):
    """dT / d(thrust), world-frame, frozen geometry and all cables taut."""
    moment=np.cross(arms,q)
    W=np.diag(1./aircraft_mass)+(q@q.T)/mass+moment@inverse_inertia@moment.T
    B=np.diag(np.sum(q*z,axis=1)/aircraft_mass)
    return np.linalg.solve(W,B),moment


def projected_increment(J,q,gradient,budget,tension,gain):
    """One equality-constrained quadratic, then common scaling along its ray.

    gradient = attachment velocity errors projected onto the three cables.
    A common scale preserves both zero vertical increment and the sign of
    the nominal incremental power. No claim for delayed realized power.
    """
    vertical=J.T@q[:,2]
    h=J.T@gradient
    weight=budget**2
    den=vertical@(weight*vertical)
    if den<1.e-12 or max(weight)<1.e-12:
        return np.zeros(3)
    direction=h-vertical*((vertical*weight)@h/den)
    du=-gain*weight/max(weight)*direction
    dt=J@du
    # Use half the remaining measured tensile margin. Never infer a rated load.
    # A frozen channel needs no scaling when its correction is already zero.
    ratio=np.divide(budget,np.abs(du),out=np.full(3,np.inf),where=du!=0.)
    scale=min(1.,np.min(ratio),
              np.min(.5*np.maximum(tension-.5,0.)/np.maximum(-dt,1.e-12)))
    return du*scale


class CableDamping:
    def __init__(self,p,u,cfg):
        self.rho=p.rho_vec_list.T.copy()
        self.mass=p.mass
        self.inv=np.linalg.inv(p.I)
        self.aircraft=np.array([a.mass for a in u])
        self.cap=np.array([a.maxF for a in u])
        self.gain=cfg['阻尼增益']
        self.reserve=cfg['最大修正比例']
        self.threshold=cfg['扰动门限_牛']
        if not (0<=self.gain<np.inf and 0<self.reserve<1 and 0<self.threshold<np.inf):
            raise ValueError('差动力参数无效')
        self.rows=[]

    def apply(self,t,pl,qd,obs,base):
        delta=np.zeros(3)
        dt=np.zeros(3)
        vertical=power=gate=0.
        status='窗口无效'
        # Activation from the measured, deadbanded residual only. No timed gate.
        if obs.status=='有效' and obs.valid.all() and min(obs.tension)>.5:
            gate=min(1.,np.linalg.norm(obs.extra)/self.threshold)
            status='低扰动'
            if gate>0:
                R=pl['rot']
                arms=self.rho@R.T
                q=-np.array([qd[i]['xi'].ravel() for i in range(3)])
                z=np.array([qd[i]['rot'][:,2] for i in range(3)])
                J,moment=tension_map(q,z,arms,self.mass,R@self.inv@R.T,self.aircraft)
                velocity=(pl['vel']-pl['vel_des']).ravel()
                omega=R@pl['omega'].ravel()
                gradient=q@velocity+moment@omega
                budget=np.maximum(0.,np.minimum.reduce([self.reserve*self.cap,base,self.cap-base]))
                delta=projected_increment(J,q,gradient,budget,obs.tension,self.gain*gate)
                dt=J@delta
                vertical=q[:,2]@dt
                power=gradient@dt
                if power>1.e-7 or abs(vertical)>1.e-7 or np.any(obs.tension+dt<=.5):
                    raise RuntimeError('差动推力预测校验失败')
                status='已计算'
        self.rows.append([t,status,gate,*base,*delta,*dt,vertical,power])
        return base+delta

    def save(self,path):
        with path.open('w',encoding='utf-8-sig',newline='') as stream:
            w=csv.writer(stream)
            w.writerow(['任务时间_秒','状态','门控系数']+
                       [f'{key}{i}_牛' for key in ('原始请求','推力修正','预测张力增量') for i in (1,2,3)]+
                       ['预测竖向支撑增量_牛','预测误差功率增量_瓦'])
            w.writerows(self.rows)
