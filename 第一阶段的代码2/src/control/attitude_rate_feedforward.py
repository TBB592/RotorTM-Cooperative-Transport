"""Optional causal desired-rate reference; never changes plant state or EOM."""
import numpy as np
from scipy.spatial.transform import Rotation

class AttitudeRateReference:
 def __init__(self,tau=.1,limit=.5):
  if tau<=0 or limit<=0:raise ValueError("tau and limit must be positive")
  self.tau,self.limit=tau,limit;self.previous=None;self.clock=None;self.value=np.zeros(3)
 def update(self,R,clock):
  R=np.asarray(R,float)
  if self.clock is not None and clock<=self.clock:return self.value.copy()
  if self.previous is not None:
   dt=clock-self.clock
   raw=Rotation.from_matrix(self.previous.T@R).as_rotvec()/dt
   # Transport the previous desired-body rate into the new desired frame.
   old=R.T@self.previous@self.value
   a=1-np.exp(-dt/self.tau);self.value=(1-a)*old+a*raw
   n=np.linalg.norm(self.value)
   if n>self.limit:self.value*=self.limit/n
  self.previous=R.copy();self.clock=clock
  return self.value.copy()

def make_rate_controller():
 from rotor_tm_control.controller import controller
 class RateController(controller):
  def __init__(self):
   super().__init__();self.rate_reference=AttitudeRateReference();self.reference_clock=None
  def set_reference_clock(self,clock):self.reference_clock=clock
  def quadrotor_attitude_controller(self,qd,params):
   if self.reference_clock is not None:
    qd['omega_des']=self.rate_reference.update(qd['rot_des'],self.reference_clock).reshape(3,1)
    self.reference_clock=None
   return super().quadrotor_attitude_controller(qd,params)
 return RateController()
