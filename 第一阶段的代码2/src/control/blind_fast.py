"""Opt-in numerical specialization for synchronous 3+1 measured rigid bodies."""
import numpy as np
from contextvars import ContextVar
from cable_damping import tension_map as differential

_owner=ContextVar('current_allocation',default=None)

def save_map(*args):
    result=differential(*args)
    team=_owner.get()
    if team is not None:team.J=result[0]
    return result

from scipy.spatial.transform import Rotation
from control_candidates import DelayedStateFilter
import joint_flight
from joint_guard import Guard

class Together(DelayedStateFilter):
    def update(self,delayed):
        if not self.local_imu or np.shape(delayed)!=(52,):
            return super().update(delayed)
        packet=np.asarray(delayed).reshape(4,13)
        output=packet.copy()
        z=packet[:,:6]
        # Identical sampling, R, A and Q. Covariance is independent of z.
        if not self.states:
            x,P=z.copy(),self.R.copy()
        else:
            x=np.array([self.states[i][0] for i in range(4)])
            P=self.states[0][1]
            x=(self.A@x.T).T
            P=self.A@P@self.A.T+self.Q
            K=np.linalg.solve((P+self.R).T,P.T).T
            x=x+(K@(z-x).T).T
            P=(np.eye(6)-K)@P
        self.states={i:(xi,P) for i,xi in enumerate(x)}
        output[:,:3]=x[:,:3]+self.delay*x[:,3:]
        output[:,3:6]=x[:,3:]
        omega=packet[0,10:]
        a=(np.zeros(3) if self.attitude_prediction=='constant_rate' else
           np.clip((omega-self.previous_rates.get(0,omega))/self.dt,-100,100))
        self.previous_rates[0]=omega.copy()
        R=Rotation.from_quat(packet[0,[7,8,9,6]])*Rotation.from_rotvec(omega*self.delay+.5*a*self.delay**2)
        output[0,6:10]=R.as_quat()[[3,0,1,2]]
        output[0,10:]=omega+a*self.delay
        return output.ravel()

class Fast(joint_flight.Flight):
    version='裕度'
    def allocate(self,base):
        tr=self.tracker
        # ReserveTracker already computes J @ (f - augmented) and J is
        # unchanged until the final request check. Cache J per call only.
        self.J=None
        token=_owner.set(self)
        try:f=Guard.allocate(self,base)
        finally:_owner.reset(token)
        if self.obs.status=='有效':
            if self.J is None:raise RuntimeError('缺少本周期张力灵敏度')
            delta=f-base
            dt=self.J@delta
            if np.any(self.obs.tension+dt<.5*(self.obs.tension+.5)-1.e-7):
                raise RuntimeError('联合增量预计张力低于保护下界')
            tr.rows[-1][3:12]=[*(self.limits-base),*delta,*dt]
        return f
