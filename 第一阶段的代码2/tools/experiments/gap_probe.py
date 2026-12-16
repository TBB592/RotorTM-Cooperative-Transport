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

    def mu(self,t):
        # Solve nominal static nullspace correction with a length-scaled
        # Jacobian, distributing the required turn among the three ropes.
        a,b,c,d=self.cfg
        old=self.static
        if norm(self.steer)>4.:
            target=old-(self.P@(self.steer*1.1)).reshape(3,3)
            size=norm(target,axis=1)[:,None]
            n=target/size
            nominal=old/norm(old,axis=1)[:,None]
            G=np.eye(3)-n[:,:,None]*n[:,None,:]
            D=(G@self.N.reshape(3,3,3))/size[:,:,None]*self.length[:,:,None]
            pos=self.rho+self.length*n
            pairs=pos-np.roll(pos,1,axis=0)
            gap=norm(pairs,axis=1)
            k=gap.argmin()
            required=max(0.,c-gap[k])
            h=pairs[k]@(D[k]-D[k-1])/gap[k]
            z=required*h/(h@h+1.e-6*d)
            self.static=old+a*(self.N@z).reshape(3,3)
        try:
            return super().mu(t)
        finally:
            self.static=old

    def refine(self,mixed,qd,w):
        self.tracker.cfg['混合']=self.cfg[1]*np.clip((norm(self.steer)-10.)/40.,0.,1.)
        return super().refine(mixed,qd,w)
