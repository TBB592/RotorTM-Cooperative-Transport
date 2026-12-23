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
    mode={'恒形':(.95,0.),'恒形角':(.95,2.),'窄形':(.6,0.),'窄形角':(.6,2.),'宽形':(1.2,0.),'宽形角':(1.2,2.)}
    preload,mix=mode[name]
    class Balanced(joint_flight.Flight):
        version='裕度'
        def mu(self,t):
            # Kinematic formation reference is slew limited. Do not collapse it
            # in response to one vehicle's instantaneous thrust shortfall.
            from equilibrium import EquilibriumTeam,feasible_gain
            from blind_transport import norm
            old=self.static
            acc=self.route.ref[2]
            nominal=old+(self.P@(self.mass*acc-self.steer*self.tracker.cfg['前馈'])).reshape(3,3)
            nominal+=self.tracker.m*(acc+[0,0,self.tracker.g])
            left=feasible_gain(nominal,self.S,self.cap)
            inc=.5*self.step_limit/max(norm(self.S,axis=1))
            target=preload
            self.inner_level+=np.clip(target-self.inner_level,-inc,inc)
            du=self.inner_level*self.S
            self.static=old+du
            try:ans=EquilibriumTeam.mu(self,t)
            finally:self.static=old
            row=self.internal_rows[-1]
            row[1:10]=du.ravel().tolist()
            row[10:16]=(self.W@du.ravel()).tolist()
            row[16:20]=[target,self.inner_level,left,self.inner_level]
            self.share_log.append([self.route.progress,self.inner_level,self.activity,
                                   *norm(self.base,axis=1),*self.cap])
            return ans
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
