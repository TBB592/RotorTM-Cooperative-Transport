"""Fixed D. Trade vertical and angular response when motor headroom is scarce."""
from pathlib import Path
import numpy as np
import joint_flight
from cable_damping import tension_map
from plan_box import solve_three
FILES=joint_flight.FILES+[Path(joint_flight.__file__)]

def project(request,cap,z,G,radius,weight):
    # Match collective acceleration and differential change of acceleration
    # at payload attachments. Map angular acceleration to equivalent N.
    if np.all(request<=cap):
        return request.copy()
    A=np.vstack((np.eye(3),np.sqrt(weight)*z,radius*G[:2]))
    f,_=solve_three(A,A@request,np.zeros(3),cap)
    return f

def choose(name):
    if name=='裕度':return joint_flight.choose(name)
    mix,preload,cone={'侧向':(0.,.95,False),'侧向角':(2.,.95,False),'侧向窄':(2.,.55,False),
        '锥内':(0.,.95,True),'锥内角':(2.,.95,True),'锥内窄':(2.,.55,True)}[name]
    class Balanced(joint_flight.Flight):
        version='裕度'
        def __init__(self,route,p,u,settings):
            super().__init__(route,p,u,settings)
            self.preload=preload
        def fused(self,team,pl,qd,original):
            if team.tracker.gain.shape[1]==45:return self.rate_output
            # Prevent an infeasible vertical request from collapsing the
            # allowable lateral component of the SO(3) attitude reference.
            # Keep total thrust control and vertical recovery downstream.
            f=original.copy()
            z=self.cap
            if cone:
                xy2=np.sum(f[:,:2]**2,axis=1)
                z=np.sqrt(z**2-np.minimum(xy2,(z*np.sin(np.deg2rad(28.)))**2))
            f[:,2]=np.minimum(f[:,2],z)
            return super().fused(team,pl,qd,f)
        def allocate(self,base):
            tr=self.tracker
            f=super().allocate(base)
            if not mix or self.obs.status!='有效':return f
            row=tr.allocation[-1]
            request=np.asarray(row[1:4])
            if np.all(request<=self.cap):return f
            inv=tr.rot@tr.inv@tr.rot.T
            J,M=tension_map(tr.q,tr.body,tr.axes@tr.rot.T,tr.mass,inv,tr.m.ravel())
            G=inv@M.T@J
            lever=np.linalg.norm(self.rho[:,:2],axis=1).mean()
            alt=project(request,self.cap,tr.body[:,2],G,self.total*lever*mix,tr.support)
            dt=J@(alt-base)
            if np.any(self.obs.tension+dt<.5*(self.obs.tension+.5)-1e-7):
                return f
            z=tr.body[:,2]
            row[4:]=[*alt,*(alt-request),z@(alt-request)]
            tr.previous+=alt-f
            tr.rows[-1][6:15]=[*(alt-base),*dt,*(self.limits-alt)]
            self.journal[-1][6]=z@(alt-base)
            self.journal[-1][10:13]=alt.tolist()
            return alt
    return Balanced
