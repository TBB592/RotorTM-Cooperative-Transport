"""Tension-weighted tangential velocity feedback with a collective support budget."""
from pathlib import Path
import numpy as np
import blind_collective
from blind_transport import limit
FILES=blind_collective.FILES+[Path(blind_collective.__file__)]

def tangent(team,pl,qd,stiffness,damping):
    # Realizable current line force from measured magnitudes and directions.
    o=team.obs
    if o.status!='有效':return np.zeros(2)
    q=o.direction
    T=o.tension
    K=T.sum()/team.lever
    if K<=0:return np.zeros(2)
    # Delayed force and measured state at that same observer timestamp.
    required=team.nominal(max(0.,team.route.progress-(o.received-o.source)))[:2]-o.extra[:2]
    dq=-np.array([qd[i]['xidot'].ravel()[:2] for i in range(3)])
    v=T@dq/K
    dp=(pl['pos_des']-pl['pos']).ravel()[:2]
    dv=(pl['vel_des']-pl['vel']).ravel()[:2]
    e=required-T@q[:,:2]+team.mass*(1.6*dp+1.2*dv)
    # Relative translational servo. The first term moves the UAVs to
    # reorient the lines, the second term dissipates transverse motion.
    tau=team.gain_time
    a=stiffness*e/(K*tau*tau)-damping*v/tau
    return limit(team.vehicle_mass*a,100.)*team.activity

MODES={'切向阻尼':(0.,.65),'切向追踪':(.4,.5),'切向快速':(.85,.95),
       '共同阻尼':(0.,1.25),'共同追踪':(.65,.25),'轻阻尼':(.20,.3)}

def choose(name):
    k,d=MODES[name]
    class Team(blind_collective.choose('支撑恢复')):
        def fused(self,team,pl,qd,original):
            if self.tracker.gain.shape[1]==45:return self.rate_output
            f=super().fused(team,pl,qd,original)
            xy=f[:,:2]+tangent(self,pl,qd,k,d)
            z=f[:,2]
            radius=np.minimum(z*np.tan(np.deg2rad(28.)),np.sqrt((.994*self.limits)**2-z*z))
            f[:,:2]=xy*np.minimum(1.,radius/np.maximum(1e-8,np.linalg.norm(xy,axis=1)))[:,None]
            self.rate_output=f
            return f
    return Team
