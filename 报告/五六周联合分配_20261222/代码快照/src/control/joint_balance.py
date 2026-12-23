"""Feedback admissibility prediction in the differential and collective support directions."""
import numpy as np
from accept_control import PreloadTeam
from blind_transport import norm

MODES={'无残':(0.,.8,0.),'半残':(.5,.8,0.),'限差':(1.,.8,1.),'限和':(1.,.8,2.),'快切':(1.,.45,0.),'慢差':(.6,.6,1.)}
class Balance(PreloadTeam):
    mode='前导'
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.res,self.mix,self.hold=MODES[self.version]
        self.base_apply=self.tracker.apply
        self.tracker.apply=self.allocate

    def allocate(self,base):
        tr=self.tracker
        if self.obs.status=='有效':
            z=tr.body[:,2]
            # Bound the disturbance-driven axial redistribution within dynamic headroom.
            d=tr.axial-base
            d-=z*(z@d)/(z@z)
            d+=tr.cfg['姿态'][1]*tr.spin
            corr=-tr.cfg['残差']*self.res*tr.residual
            if self.hold:
                free=self.cap-base
                denom=corr if self.hold==1 else corr+d
                room=free-d if self.hold==1 else free
                ratio=np.divide(room,denom,out=np.ones(3),where=denom>1.e-6)
                scale=np.clip(ratio.min(),0.,1.)
                if self.hold==2:tr.axial=base+scale*d-tr.cfg['姿态'][1]*tr.spin
                corr*=scale
            tr.residual=-corr/tr.cfg['残差']
        return self.base_apply(base)
def choose(name):
    class Candidate(Balance):version=name
    return Candidate
