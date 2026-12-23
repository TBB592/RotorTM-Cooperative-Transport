"""Project the slow force demand into admissible equilibrium and tangent tracks."""
from accept_control import PreloadTeam
from blind_transport import norm
from reserve_tracking import tangent_gain
import numpy as np

MODES={'收拢':(.55,1.,0.),'中展':(.75,1.,0.),'宽展':(1.25,1.,0.),'分轴':(.95,0.,1.),'降噪':(.95,.4,.6),'柔轨':(.75,.4,.6)}
class Shape(PreloadTeam):
    mode='前导'
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.preload,self.feed,self.couple=MODES[self.version]
        tr=self.tracker
        actual=self.static+self.preload*self.S
        tr.plane,tr.gain=tangent_gain(p,u,actual,tr.cfg['尺度'])
        _,self.rateK=tangent_gain(p,u,actual,list(tr.cfg['尺度'])+[self.diffcost])

    def recover(self,team,pl,qd,original):
        # Avoid commanding the formation to follow fast velocity changes
        # in the virtual-force directions while nearing thrust limits.
        if self.obs.status=='有效':
            velocity=np.stack([qd[i]['vel'].ravel() for i in range(3)])
            predicted=self.obs.direction-.29*np.stack([qd[i]['xidot'].ravel() for i in range(3)])
            n=self.base/norm(self.base,axis=1,keepdims=True)
            risk=np.clip(norm(predicted-n,axis=1).max()/.10,0.,1.)
            original=original.copy()
            original-=.8*2.*self.vehicle_mass*self.velocity*(1.-self.feed)*risk
            # Keep the mean horizontal demand, average redundant differential motion.
            err=original[:,:2]-self.base[:,:2]
            original[:,:2]-=self.couple*risk*(err-err.mean(axis=0))
        return super().recover(team,pl,qd,original)
def choose(name):
    class Candidate(Shape):version=name
    return Candidate
