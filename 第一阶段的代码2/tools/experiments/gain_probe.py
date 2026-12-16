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

    def refine(self,mixed,qd,w):
        a,b,c,d=self.cfg
        self.smooth+=.05*(self.base-self.smooth)
        if self.counter%15==0 and norm(self.last_eq-self.smooth)>2.:
            self.last_eq=self.smooth.copy()
            target=self.static+a*(self.smooth-self.static)
            self.tracker.plane,self.tracker.gain=tangent_gain(self.p,self.u,target,self.tracker.cfg['尺度'])
        self.counter+=1
        gate=np.clip((norm(self.steer)-10.)/40.,0.,1.)
        self.tracker.cfg['混合']=b*gate
        self.tracker.cfg['姿态']=[0,175.*(1.-gate*c)]
        self.tracker.cfg['残差']=3.2*(1.-gate*d)
        return super().refine(mixed,qd,w)
