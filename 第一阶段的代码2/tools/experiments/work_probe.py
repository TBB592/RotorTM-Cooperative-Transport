"""Development probe only. Remove positive incremental rotational power from
the downstream thrust projection, with no knowledge of actual wind or state.
"""
import numpy as np
from equilibrium import EquilibriumTeam as FrozenTeam
from reserve_tracking import ReserveTracking
from cable_damping import tension_map


def remove_work(u, demand, h, J, margin, vertical, loss):
    """Minimum Euclidean correction along a thrust-decrease-only ray.
    h is the local rotational power gradient wrt axial thrust.
    """
    work=h@(u-demand)
    ray=np.maximum(h,0.)
    if work<=0 or ray@ray<=1.e-14:
        return u
    down=work*ray/(ray@ray)
    scale=min(1.,loss/(vertical@down),
              np.min(u/np.maximum(1.e-12,down)),
              np.min(margin/np.maximum(1.e-12,J@down)))
    return u-max(0.,scale)*down


class Probe(ReserveTracking):
    def apply(self,base):
        u=super().apply(base)
        if self.obs.status!='有效':
            return u
        raw=np.asarray(self.allocation[-1][1:4])
        if np.array_equal(u,raw):
            return u
        R=self.rot
        J,arms=tension_map(self.q,self.body,self.axes@R.T,self.mass,R@self.inv@R.T,self.m.ravel())
        omega=R@self.payload['omega'].ravel()
        h=J.T@(arms@omega)
        margin=.5*(self.obs.tension-.5)+J@(u-base)
        v=remove_work(u,raw,h,J,margin,self.body[:,2],self.loss)
        self.previous=v-base
        return v


class EquilibriumTeam(FrozenTeam):
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.tracker=Probe(p,u,self,settings['余量控制'].copy())
        self.tracker.loss=settings['支撑损失比例']*(p.mass+self.tracker.m.sum())*p.grav
