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
        result=super().refine(mixed,qd,w)
        if self.obs.status=='有效' and gate:
            from cable_damping import tension_map
            r=self.tracker
            R=r.rot
            J,A=tension_map(r.q,r.body,r.axes@R.T,r.mass,R@r.inv@R.T,r.m.ravel())
            pl=r.payload
            v=(pl['vel']-pl['vel_des']).ravel()
            x=(pl['pos']-pl['pos_des']).ravel()
            omega=R@pl['omega'].ravel()
            a,b,c=self.cfg[4:]
            h=J.T@(r.q[:,:2]@(a*v+b*x)[:2]+c*A@omega)
            self.tracker.axial-=gate*h
        return result
