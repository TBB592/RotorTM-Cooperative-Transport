"""Research X-quad rotor force allocation. Yaw coefficient is declared, not measured."""
import numpy as np
from scipy.optimize import lsq_linear
class QuadWrenchActuator:
 def __init__(self,arm_length,max_total_thrust,yaw_force_ratio=.01):
  if min(arm_length,max_total_thrust,yaw_force_ratio)<=0:raise ValueError('Positive actuator settings required')
  l=arm_length/np.sqrt(2);x=np.array([l,-l,-l,l]);y=np.array([l,l,-l,-l]);spin=np.array([1,-1,1,-1])
  self.B=np.vstack([np.ones(4),y,-x,yaw_force_ratio*spin]);self.inv=np.linalg.inv(self.B);self.max_force=max_total_thrust/4
  self.scale=np.array([max_total_thrust,arm_length*max_total_thrust,arm_length*max_total_thrust,yaw_force_ratio*max_total_thrust])
 def apply(self,collective,moment):
  w=np.r_[float(collective),np.asarray(moment,dtype=float).reshape(3)]
  if not np.isfinite(w).all():raise ValueError('Nonfinite actuator request')
  f=self.inv@w
  if f.min()<-1e-10 or f.max()>self.max_force+1e-10:
   A=self.B/self.scale[:,None];b=w/self.scale
   # More weight on collective and roll/pitch, while enforcing rotor bounds.
   weights=np.array([4.,2.,2.,1.]);f=lsq_linear(A*weights[:,None],b*weights,bounds=(0,self.max_force),tol=1e-12).x
  f=np.clip(f,0,self.max_force);actual=self.B@f
  return float(actual[0]),actual[1:].copy(),f

class TeamWrenchActuator:
 def __init__(self,uavs,yaw_force_ratio=.01):
  self.units=[QuadWrenchActuator(u.arm_length,u.maxF,yaw_force_ratio) for u in uavs]
  self.max=np.array([u.maxF for u in uavs]);self.rotor_forces=np.zeros((len(uavs),4))
 def apply(self,force,moment):
  result=[a.apply(f,m) for a,f,m in zip(self.units,force,moment)]
  self.rotor_forces=np.array([x[2] for x in result])
  return np.array([x[0] for x in result]),np.array([x[1] for x in result])
