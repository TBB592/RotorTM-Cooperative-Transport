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
    mix={'角支撑':1.,'等支撑':.25,'缓支撑':.075}[name]
    class Balanced(joint_flight.Flight):
        version='裕度'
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
