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
    mix,preload,guard={'角优先':(5.,.95,0.),'保角':(12.,.95,0.),'保角窄':(8.,.55,0.),
            '绳向':(4.,.95,1.),'绳向窄':(4.,.55,1.),'绳向强':(8.,.75,2.)}[name]
    class Balanced(joint_flight.Flight):
        version='裕度'
        def __init__(self,route,p,u,settings):
            super().__init__(route,p,u,settings)
            self.preload=preload

        def recover(self,team,pl,qd,original):
            # Relative UAV drift need not wait for a payload position error.
            # Feed predictive, mean-free transverse correction to the existing
            # attitude/tilt/slew budgets. No addition after the moment check.
            if guard and self.obs.status=='有效':
                from blind_transport import norm
                dq=-np.stack([qd[i]['xidot'].ravel() for i in range(3)])
                target=self.base/norm(self.base,axis=1,keepdims=True)
                err=(target-self.obs.direction-.29*dq)*self.length
                a=err[:,:2]/(.66**2)
                a-=a.mean(axis=0)
                factor=min(1.,norm(err,axis=1).max()/.5)
                original=original.copy()
                original[:,:2]+=guard*self.vehicle_mass*a*factor
            return super().recover(team,pl,qd,original)

        def allocate(self,base):
            tr=self.tracker
            f=super().allocate(base)
            if self.obs.status!='有效':return f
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
