"""Direction recovery using lag-aware allocation of the remaining request slew."""
import numpy as np
from accept_control import PreloadTeam
from blind_transport import norm

# extra rate authority, vertical support gain, constant activity or risk gating
MODES={'持续':(.96,0.,1),'渐入':(.98,0.,0),'抬升':(.96,1.,1),'共担':(.90,1.,1),'分流':(.98,.5,2)}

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
        if self.kind!=1 and self.obs.status=='有效':
            n=self.base/norm(self.base,axis=1,keepdims=True)
            dq=-np.array([qd[i]['xidot'].ravel() for i in range(3)])
            ahead=self.obs.direction+.29*dq
            risk=np.clip((norm(ahead-n,axis=1).max()-.035)/.085,0.,1.)
            self.share=max(risk,self.share*.995)
            self.mix=.8+(self.top-.8)*self.share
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
