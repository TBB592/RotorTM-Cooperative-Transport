"""Differential/collective force allocation in nominal coordinates."""
from blind_transport import Team,norm
from reserve_tracking import ReserveTracking,reserve_project
import numpy as np


class Coordinator(ReserveTracking):
    def feedback(self,team,pl,qd,original):
        f=super().feedback(team,pl,qd,original)
        self.team=team
        z=self.body[:,2]
        self.gate=np.clip((norm(team.steer)-15.)/45.,0.,1.)
        x=(pl['pos_des']-pl['pos']).ravel()[2]
        v=(pl['vel_des']-pl['vel']).ravel()[2]
        self.support_target=(self.mass+self.m.sum())*(self.g+pl['acc_des'].ravel()[2])+team.base[:,2].sum()-self.mass*(self.g+pl['acc_des'].ravel()[2])
        self.tracking=np.array([x,v])
        return f

    def apply(self,base):
        a,b,c,d,e=self.team.cfg
        # Original requested differential before per-aircraft saturation.
        z=self.body[:,2]
        u=super().apply(base)
        if self.gate==0 or self.obs.status!='有效':
            return u
        raw=np.array(self.allocation[-1][1:4])
        collective=self.support_target+(self.mass+self.m.sum())*(self.tracking@[b,c])
        target=(1.-a)*(z@raw)+a*collective
        requested=raw+(target-z@raw)*z/(z@z)
        if d:
            full=self.axial+175*self.spin-3.2*self.residual
            full+=z*((target-z@full)/(z@z))
            requested+=d*(full-requested)
        requested=raw+self.gate*(requested-raw)
        bound=(1.-self.headroom)*self.limits
        new=reserve_project(requested,z,bound,e)
        self.previous=new-base
        return new


class EquilibriumTeam(Team):
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.cfg=settings['平衡分配']
        self.tracker=Coordinator(p,u,self,settings['余量控制'])
