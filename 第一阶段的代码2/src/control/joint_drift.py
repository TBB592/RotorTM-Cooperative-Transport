"""Direction recovery using lag-aware allocation of the remaining request slew."""
import numpy as np
from accept_control import PreloadTeam
from blind_transport import norm

# extra rate authority, vertical support gain, constant activity or risk gating
MODES={'低速':(.80,.5,.08),'中速':(.8,.5,.16),'差速':(.8,.5,-.16),'纯差':(.8,0.,-.12),'整速':(.8,0.,.12)}
class Rate(PreloadTeam):
    mode='前导'
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.top,self.zfeed,self.kind=MODES[self.version]
        self.mix=self.top if self.kind==1 else .8
        self.base_apply=self.tracker.apply
        self.tracker.apply=self.allocate
        self.share=0.

    def recover(self,team,pl,qd,original):
        if self.obs.status=='有效':
            b=np.array([qd[i]['rot'][:,2] for i in range(3)])
            w=np.array([qd[i]['rot']@qd[i]['omega'].ravel() for i in range(3)])
            brake=np.cross(w,b)[:,:2]*norm(self.base+self.tracker.m*[0,0,self.tracker.g],axis=1)[:,None]
            if self.kind<0:brake-=brake.mean(axis=0)
            original=original.copy()
            original[:,:2]-=abs(self.kind)*self.activity*brake
        return super().recover(team,pl,qd,original)

    def allocate(self,base):
        tr=self.tracker
        if self.zfeed and self.obs.status=='有效':
            z=tr.body[:,2]
            pl=tr.payload
            e=(pl['pos_des']-pl['pos']).ravel()[2]
            v=(pl['vel_des']-pl['vel']).ravel()[2]
            # Use the attainable vertical resultant to remove common-mode sag
            # before the differential attitude channel, preserving its nullspace.
            dz=np.clip(240.*(1.6*e+1.2*v)-self.obs.extra[2],-75.,105.)
            base=base+z*(tr.activation*self.zfeed*dz/(z@z))
        return self.base_apply(base)

def choose(name):
    class Candidate(Rate):version=name
    return Candidate
