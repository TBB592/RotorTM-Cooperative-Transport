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
        a,b,c,d=self.cfg[:4]
        old=self.static
        if norm(self.steer)>4.:
            target=old-(self.P@(self.steer*1.1)).reshape(3,3)
            size=norm(target,axis=1)[:,None]
            n=target/size
            nominal=old/norm(old,axis=1)[:,None]
            G=np.eye(3)-n[:,:,None]*n[:,None,:]
            D=(G@self.N.reshape(3,3,3))/size[:,:,None]*self.length[:,:,None]
            q=(n-nominal)*self.length
            Y=q-q.mean(axis=0)*c
            H=(D-D.mean(axis=0)*c).reshape(9,3)
            z=np.linalg.solve(H.T@H+d*.0001*np.eye(3),-H.T@Y.ravel())
            self.static=old+a*(self.N@z).reshape(3,3)
        try:
            return super().mu(t)
        finally:
            self.static=old

    def refine(self,mixed,qd,w):
        gate=np.clip((norm(self.steer)-10.)/40.,0.,1.)
        self.tracker.cfg['混合']=self.cfg[1]*gate
        a,b,c,d=self.cfg[4:]
        v=self.velocity[:,:2]
        # Select relative and common motion of the force triangle separately.
        avg=v.mean(0)
        delta=(a-1)*avg+(b-1)*(v-avg)
        m=np.asarray(mixed).copy()
        m[:,:2]+=gate*65.*2.15*w*delta
        vx=np.stack([qd[i]['vel'].ravel()[:2] for i in range(3)])
        ev=self.tracker.payload['vel_des'].ravel()[:2]-vx
        m[:,:2]+=gate*65.*(c*ev.mean(0)+d*(ev-ev.mean(0)))
        return super().refine(m,qd,w)
