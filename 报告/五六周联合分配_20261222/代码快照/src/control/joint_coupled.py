"""Predict differential shape drift, use the vertical budget jointly with axial correction."""
import numpy as np
from accept_control import PreloadTeam
from blind_transport import norm
MODES={'竖补':(1.,1.,1.),'空间':(.6,1.,1.),'刚度':(1.,1.4,1.),'轴强':(.75,1.5,1.25),'均化':(1.,1.,1.2),'纵偏':(.7,.6,.6)}
class Coupled(PreloadTeam):
    mode='前导'
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.couple,self.lift,self.ax=MODES[self.version]
        self.base_apply=self.tracker.apply
        self.tracker.apply=self.allocate
        self.risk_now=0.

    def recover(self,team,pl,qd,original):
        tr=self.tracker
        if self.obs.status=='有效':
            predicted=self.obs.direction-.29*np.stack([qd[i]['xidot'].ravel() for i in range(3)])
            n=self.base/norm(self.base,axis=1,keepdims=True)
            risk=np.clip(norm(predicted-n,axis=1).max()/.10,0.,1.)
            self.risk_now=risk
            original=original.copy()
            original-=.8*2.*self.vehicle_mass*self.velocity*self.couple*risk
            err=original[:,:2]-self.base[:,:2]
            original[:,:2]-=self.couple*risk*(err-err.mean(axis=0))
        ans=super().recover(team,pl,qd,original)
        tr.residual*=self.ax
        return ans

    def allocate(self,base):
        tr=self.tracker
        if self.obs.status=='有效':
            z=tr.body[:,2]
            pl=tr.payload
            e=(pl['pos_des']-pl['pos']).ravel()[2]
            v=(pl['vel_des']-pl['vel']).ravel()[2]
            mass=self.mass+tr.m.sum()
            dz=np.clip(mass*(1.6*e+1.2*v)-self.obs.extra[2],-75.,105.)
            base=base+z*(tr.activation*self.lift*dz/(z@z))
        return self.base_apply(base)

def choose(name):
    class Candidate(Coupled):version=name
    return Candidate
