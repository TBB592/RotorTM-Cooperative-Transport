"""Causal reference-equilibrium tension allocation. No access to airloads."""
from collections import deque
import numpy as np
from blind_transport import Team,limit,norm
from scipy.spatial.transform import Rotation


def equivalent(f,v,R,desired,area,velocity,attitude):
    k=.5*1.225*1.05
    # Reconstruct an equivalent relative flow, only to transform the wrench.
    c=k*(abs(f@R)@area)
    if c<1.e-8:
        return np.zeros(3)
    rel=f/np.sqrt(c)
    corrected=rel+velocity*(v-desired)
    section=(1.-attitude)*(abs(corrected@R)@area)+attitude*(abs(corrected)@area)
    return k*(section*corrected+(abs(desired)@area)*desired)


class EquilibriumTeam(Team):
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.cfg=settings['平衡分配']
        self.past=deque(maxlen=11)
        self.eq=np.zeros(3)
        self.detail=[]

    def mu(self,t):
        o=self.obs
        raw=o.extra.copy()
        diff=np.zeros(3)
        if o.status=='有效' and len(self.past)==11:
            R=self.past[0]
            v=(o.history[0][0]+o.history[-1][0])*.5
            a,b,g,d=self.cfg
            eq=equivalent(o.raw,v,R,self.route.ref[1],o.area,a,b)
            diff=limit(eq-(o.raw-o.drag),120.)
            self.eq+=.15*(diff-self.eq)
            o.extra=limit(raw+g*self.eq*min(1.,max(0.,(norm(raw)-8.)/20.)),225.)
        else:
            self.eq.fill(0.)
        try:
            self.detail.append([t,*raw,*diff,*o.extra])
            return super().mu(t)
        finally:
            o.extra=raw

    def shared_acceleration(self,pl):
        self.past.append(pl['rot'].copy())
        return super().shared_acceleration(pl)

    def refine(self,mixed,qd,w):
        result=super().refine(mixed,qd,w)
        if self.obs.status=='有效':
            q=self.tracker.q
            residual=q[:,:2]@self.eq[:2]
            self.tracker.residual+=self.cfg[3]*(residual-residual.mean())
        return result
