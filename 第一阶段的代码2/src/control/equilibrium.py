"""Measured disturbance -> null-space preload -> capped axial support.
The control loop takes no atmospheric or simulator-truth input."""
import csv
import numpy as np
from blind_transport import Team,norm
from constrained_allocation import wrench_matrix


def feasible_gain(force,internal,budget):
    """Largest positive root of |F_i + lambda S_i| <= B_i, for a feasible F."""
    c=np.sum(force**2,axis=1)-budget**2
    if np.any(c>0.):
        return 0.
    a=np.sum(internal**2,axis=1)
    b=np.sum(internal*force,axis=1)
    upper=np.divide(np.sqrt(np.maximum(0.,b*b-a*c))-b,a,
                    out=np.full_like(b,np.inf),where=a>1.e-12)
    return float(upper.min())


class EquilibriumTeam(Team):
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.cfg=settings['平衡分配']
        a,b,c,d=self.cfg
        if not (np.isfinite(self.cfg).all() and a>=0. and 0.<=b<=1. and c>0. and d>0.):
            raise ValueError('内力参数越界')
        self.W=wrench_matrix(np.eye(3),self.rho.T)
        if np.linalg.matrix_rank(self.W)!=6:
            raise ValueError('三吊点构型退化')
        N=np.linalg.svd(self.W,full_matrices=True)[2][6:].T
        self.S=(N@(N.T@self.static.ravel())).reshape(3,3)
        self.bias=0.
        self.tracker.cfg=self.tracker.cfg.copy()
        self.cap=self.limits*(1.-self.tracker.headroom)
        self.internal_rows=[]

    def mu(self,t):
        # Subtract the already deployed internal component before budgeting.
        # Last measured disturbance and current reference only.
        a,b,c,d=self.cfg
        old=self.static
        active=self.obs.status=='有效'
        goal=a*np.clip((norm(self.steer)-10.)/c,0.,1.) if active else 0.
        trial=self.bias+(-np.expm1(-.01/d))*(goal-self.bias)
        acc=self.route.ref[2]
        support=self.tracker.m*(acc+[0,0,self.tracker.g])
        nominal=old+(self.P@(self.mass*acc-self.steer*self.tracker.cfg['前馈'])).reshape(3,3)+support
        bound=feasible_gain(nominal,self.S,self.cap)
        self.bias=min(trial,bound)
        du=self.bias*self.S
        self.static=old+du
        prev=self.last.copy()
        try:
            allocated=super().mu(t)
        finally:
            self.static=old
        self.internal_rows.append([t,*du.ravel(),*(self.W@du.ravel()),goal,trial,bound,
             self.bias,norm(self.steer),int(active),np.max(norm(allocated-prev,axis=1))/.01,
             np.min(self.cap-norm(nominal+du,axis=1))])
        return allocated

    def refine(self,mixed,qd,w):
        self.tracker.cfg['混合']=self.cfg[1]*np.clip((norm(self.steer)-10.)/40.,0.,1.)
        return super().refine(mixed,qd,w)

    def save(self,path):
        super().save(path)
        with path.with_name('内力优化.csv').open('w',encoding='utf-8-sig',newline='') as f:
            writer=csv.writer(f)
            writer.writerow(['任务时间_秒']+[f'名义内力{i}{k}_牛' for i in (1,2,3) for k in 'XYZ']+
                [k+i for k in ('名义合力残差_牛','名义力矩残差_牛米') for i in 'XYZ']+
                ['目标','滤波后','动力上界','内力比例','滤后外力_牛','观测有效','分配前段峰值变化率_牛每秒','准静态请求余量_牛'])
            writer.writerows(self.internal_rows)
