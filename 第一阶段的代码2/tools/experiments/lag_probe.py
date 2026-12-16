"""Cooperative decomposition of commanded and realized force."""
from blind_transport import Team,norm
import numpy as np


class EquilibriumTeam(Team):
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.cfg=settings['平衡分配']

    def refine(self,mixed,qd,w):
        a,b,c,d=self.cfg
        f=np.asarray(mixed).copy()
        gate=np.clip((norm(self.steer)-8.)/32.,0.,1.)
        if gate:
            z=np.stack([qd[i]['rot'][:,2] for i in range(3)])
            omega=np.stack([qd[i]['rot']@qd[i]['omega'].ravel() for i in range(3)])
            rate=np.cross(omega,z)
            scale=norm(f,axis=1)[:,None]
            gap=(f-scale*(z+c*rate))[:,:2]
            avg=gap.mean(axis=0)
            f[:,:2]+=gate*(a*avg+b*(gap-avg))
            f[:,:2]-=gate*d*(self.obs.extra-self.steer)[:2]/3.
        return super().refine(f,qd,w)
