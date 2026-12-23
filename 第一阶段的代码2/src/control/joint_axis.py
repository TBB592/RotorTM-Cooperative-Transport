"""Resolve disturbances along and across the measured moving equilibrium."""
import numpy as np
from accept_control import PreloadTeam
from blind_transport import norm

MODES={'去快':(0.,1.,0.),'增强':(1.5,1.,0.),'增力':(1.,1.45,0.),'双增':(1.5,1.4,.4),'轴力':(.35,1.35,.6)}
class Axis(PreloadTeam):
    mode='前导'
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.motion,self.load,self.lift=MODES[self.version]
        self.base_apply=self.tracker.apply
        self.tracker.apply=self.allocate
        self.slow=np.zeros(2)

    def recover(self,team,pl,qd,original):
        tr=self.tracker
        if self.obs.status=='有效':
            # Apply fast lateral correction relative to the moving mean load axis.
            axis=self.steer[:2]/max(norm(self.steer[:2]),15.)
            D=np.eye(2)-np.outer(axis,axis)
            original=original.copy()
            original[:,:2]+=(self.motion-1.)*(D@self.correction)
        f=super().recover(team,pl,qd,original)
        if self.obs.status=='有效':
            tr.residual*=self.load
        return f

    def allocate(self,base):
        tr=self.tracker
        if self.lift and self.obs.status=='有效':
            z=tr.body[:,2]
            pl=tr.payload
            e=(pl['pos_des']-pl['pos']).ravel()[2]
            v=(pl['vel_des']-pl['vel']).ravel()[2]
            dz=np.clip(240.*(1.6*e+1.2*v)-self.obs.extra[2],-75.,105.)
            base=base+z*(tr.activation*self.lift*dz/(z@z))
        return self.base_apply(base)

def choose(name):
    class Candidate(Axis):version=name
    return Candidate
