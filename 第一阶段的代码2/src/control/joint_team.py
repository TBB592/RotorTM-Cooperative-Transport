"""Fixed-clock study. No access to wind, plant, vehicle fault identity, or mission events."""
import numpy as np
from accept_control import PreloadTeam
from blind_transport import norm
from cable_damping import tension_map
from plan_box import solve_three

MODES={'协调':(1.,0.,0.),'支撑':(.25,1.,0.),'联合':(1.,1.,0.),'余度':(1.,.5,1.)}

class JointTeam(PreloadTeam):
    mode='前导'
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.diff,self.lift,self.cone=MODES[self.version]
        self.fallback=self.tracker.apply
        self.tracker.apply=self.allocate
        self.journal=[]

    def recover(self,team,pl,qd,original):
        f=super().recover(team,pl,qd,original)
        if self.cone and self.obs.status=='有效':
            # Preserve feasible horizontal request when the shared vertical reference shifts.
            z=self.base[:,2]+self.tracker.m[:,0]*(pl['acc_des'][2,0]+self.tracker.g)
            z=np.minimum(z,.99*self.cap)
            f[:,2]+=self.cone*self.activity*(z-f[:,2])
            radius=np.minimum(f[:,2]*.5317,np.sqrt((.994*self.limits)**2-f[:,2]**2))
            f[:,:2]*=np.minimum(1.,radius/np.maximum(norm(f[:,:2],axis=1),1.e-6))[:,None]
        return f

    def allocate(self,base):
        tr=self.tracker
        o=self.obs
        if o.status!='有效':return self.fallback(base)
        z=tr.body[:,2]
        move=tr.axial-base
        move-=z*((z@move)/(z@z))
        move+=tr.cfg['姿态'][1]*tr.spin-tr.cfg['残差']*tr.residual
        tr.activation=max(tr.activation*.995,min(1.,max(0.,(norm(o.extra)-4.)/8.)))
        J,_=tension_map(tr.q,tr.body,tr.axes@tr.rot.T,tr.mass,tr.rot@tr.inv@tr.rot.T,tr.m.ravel())
        target=base+tr.activation*np.clip(move,-120.,120.)
        pl=tr.payload
        # Nominal vertical support for the payload and three vehicles. Include
        # vertical drag at the measured velocities; no wind-speed input.
        vz=pl['vel'].ravel()[2]
        ez=(pl['pos_des']-pl['pos']).ravel()[2]
        ev=(pl['vel_des']-pl['vel']).ravel()[2]
        weight=tr.mass+tr.m.sum()
        required=weight*(tr.g+pl['acc_des'].ravel()[2]+2.*ez+1.9*ev)-o.raw[2]+3.*.6125*abs(vz)*vz
        target+=z*(self.lift*tr.activation*np.clip(required-z@base,-150.,150.)/(z@z))
        # Weight differential acceleration (attitude) against vertical resultant.
        axis=z/norm(z)
        cost=np.eye(3)+(np.sqrt(self.diff)-1.)*np.outer(axis,axis)
        f=target
        if np.any(target>self.cap) or np.any(target<0.):
            f,_=solve_three(cost,cost@target,np.zeros(3),self.cap)
        delta=f-base
        if np.any(o.tension+J@delta<.5*(o.tension+.5)-1.e-7):
            raise RuntimeError('预计张力低于保护下界')
        tr.previous=delta
        tr.allocation.append([tr.time,*target,*f,*(f-target),z@(f-target)])
        tr.rows.append([tr.time,tr.activation,tr.activation,*(tr.limits-base),*delta,*(J@delta),*(tr.limits-f),*tr.before,*tr.predicted])
        return f

def choose(name):
    class Candidate(JointTeam):
        version=name
    return Candidate
