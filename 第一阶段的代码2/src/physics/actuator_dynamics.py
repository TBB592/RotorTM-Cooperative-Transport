"""Explicit aggregate actuator sensitivity model, not manufacturer calibration."""
import numpy as np
class AggregateActuators:
 def __init__(self,force_limits,moment_limits,tau=.05,force_rate=3000.,moment_rate=1000.,initial_force=None):
  self.limits=np.asarray(force_limits,float);self.mlimits=np.asarray(moment_limits,float);self.tau=float(tau);self.frate=float(force_rate);self.mrate=float(moment_rate)
  if self.mlimits.shape!=(len(self.limits),3) or np.any(self.limits<=0) or np.any(self.mlimits<=0) or min(self.tau,self.frate,self.mrate)<0:raise ValueError('Invalid actuator settings')
  self.force=np.zeros_like(self.limits) if initial_force is None else np.clip(np.asarray(initial_force,float),0,self.limits);self.moment=np.zeros_like(self.mlimits);self.rows=[]
 def step(self,force,moment,dt,clock=0.):
  f=np.asarray(force,float);m=np.asarray(moment,float)
  if f.shape!=self.force.shape or m.shape!=self.moment.shape or not np.isfinite(np.r_[f,m.ravel(),dt]).all() or dt<=0:raise ValueError('Invalid actuator request')
  target=np.clip(f,0,self.limits);mtarget=np.clip(m,-self.mlimits,self.mlimits);self.saturated=bool(np.any(abs(f-target)>1e-9) or np.any(abs(m-mtarget)>1e-9));alpha=1. if self.tau==0 else -np.expm1(-dt/self.tau)
  self.force+=np.clip(alpha*(target-self.force),-self.frate*dt,self.frate*dt);self.moment+=np.clip(alpha*(mtarget-self.moment),-self.mrate*dt,self.mrate*dt)
  self.rows.append([clock,*f,*target,*self.force,*m.ravel(),*mtarget.ravel(),*self.moment.ravel()])
  return self.force.copy(),self.moment.copy()
 def save(self,path):
  import csv
  n=len(self.limits);h=['物理时间_秒']
  h += [f'无人机{i+1}{k}总推力_牛' for k in ['请求','限幅后','实际'] for i in range(n)]
  h += [f'无人机{i+1}{k}力矩{a}_牛米' for k in ['请求','限幅后','实际'] for i in range(n) for a in 'XYZ']
  with open(path,'w',encoding='utf-8-sig',newline='') as f:w=csv.writer(f);w.writerow(h);w.writerows(self.rows)
