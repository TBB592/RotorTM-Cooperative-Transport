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

        self.lo=self.tracker.gain.copy()
        self.hi=tangent_gain(p,u,self.static+self.cfg[5]*self.S,self.tracker.cfg['尺度'])[1]

    def mu(self,t):
        a,b,c,d,r=self.cfg[:5]
        old=self.static
        goal=a*np.clip((norm(self.steer)-10.)/c,0.,1.)
        tau=d if goal>self.bias else r
        self.bias+=(-np.expm1(-.01/tau))*(goal-self.bias)
        self.tracker.gain=self.lo+(self.hi-self.lo)*self.bias/a
        self.static=old+self.bias*self.S
        try:
            return super().mu(t)
        finally:
            self.static=old

    def refine(self,mixed,qd,w):
        self.tracker.cfg['混合']=self.cfg[1]*np.clip((norm(self.steer)-10.)/40.,0.,1.)
        return super().refine(mixed,qd,w)
