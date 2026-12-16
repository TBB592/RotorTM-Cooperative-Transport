"""Local tension sensitivity at the evolving equilibrium."""
import numpy as np
from blind_transport import Team,norm
from reserve_tracking import tangent_gain


class EquilibriumTeam(Team):
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.p=p
        self.u=u
        self.cfg=settings['平衡分配']
        self.last_eq=self.static.copy()
        self.smooth=self.static.copy()
        self.counter=0

        from constrained_allocation import wrench_matrix
        W=wrench_matrix(np.eye(3),self.rho.T)
        self.N=np.linalg.svd(W,full_matrices=True)[2][6:].T

        self.bias=0.
        self.S=(self.N@(self.N.T@self.static.ravel())).reshape(3,3)

    def mu(self,t):
        a,b,c,d=self.cfg[:4]
        old=self.static
        goal=a*np.clip((norm(self.steer)-10.)/c,0.,1.)
        self.bias+=(-np.expm1(-.01/d))*(goal-self.bias)
        self.static=old+self.bias*self.S
        try:
            return super().mu(t)
        finally:
            self.static=old

    def refine(self,mixed,qd,w):
        self.tracker.cfg['混合']=self.cfg[1]*np.clip((norm(self.steer)-10.)/40.,0.,1.)
        f=np.asarray(mixed).copy()
        pos=np.stack([qd[i]['pos'].ravel() for i in range(3)])
        vel=np.stack([qd[i]['vel'].ravel() for i in range(3)])
        base=np.array([0.,0.,1.])
        arm=np.cross(base,self.pos)
        a,b,c=self.cfg[4:]
        e=pos-self.pos
        v=vel-self.velocity
        self.yaw=(arm*(e-e.mean(0))).sum()/(arm*arm).sum()
        self.spin=(arm*(v-v.mean(0))).sum()/(arm*arm).sum()
        pl=self.tracker.payload
        f-=arm*(a*self.yaw+b*self.spin+c*pl['omega'].ravel()[2])*np.clip(self.bias/.5,0.,1.)
        return super().refine(f,qd,w)
