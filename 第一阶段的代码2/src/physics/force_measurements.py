"""Simulated load-cell backend. Truth stays here; packet carries measurements only.
World-frame force acts ON payload. Research sensor limits, not hardware calibration.
"""
from dataclasses import dataclass
import numpy as np
@dataclass(frozen=True)
class ForcePacket:
 timestamp: float
 forces: object
 valid: object
 frame: str = 'world_force_on_payload'
 def __post_init__(self):
  f=np.array(self.forces,float,copy=True);v=np.array(self.valid,bool,copy=True)
  if f.ndim!=2 or f.shape[1]!=3 or v.shape!=(len(f),):raise ValueError('Invalid force packet shape')
  f.setflags(write=False);v.setflags(write=False)
  object.__setattr__(self,'forces',f);object.__setattr__(self,'valid',v)
class SimulatedLoadCells:
 def __init__(self,noise=0.,seed=0,range_newtons=1000.,minimum=.5):
  self.rng=np.random.default_rng(seed);self.noise=noise;self.range=range_newtons;self.minimum=minimum;self.rows=[]
 def sample(self,plant,clock):
  from rotor_tm_utils import utilslib
  x=plant.state;dx=plant.integration.consistent_rhs(clock,x);truth=[];valid=[]
  for i,u in enumerate(plant.model.uav_params):
   k=13*(i+1);R=utilslib.QuatToRot(x[k+6:k+10])
   f=R@np.array([0.,0.,plant.model.uav_F[i]])-u.mass*(dx[k+3:k+6]+[0,0,u.grav]);truth.append(f)
   valid.append(not bool(plant.model.cable_is_slack[i]))
  truth=np.asarray(truth)
  # Subtract only the cable constraint in the UAV balance. Air loads on
  # the UAV and its line endpoint must not be aliased into axial tension.
  if getattr(plant.model,'air_force',None) is not None:truth+=plant.model.air_force
  self.truth=truth.copy()
  measured=truth+self.rng.normal(0,self.noise,truth.shape)
  norm=np.linalg.norm(measured,axis=1)
  valid=np.asarray(valid)&np.isfinite(measured).all(axis=1)&(norm>=self.minimum)&(norm<=self.range)
  self.rows.append([clock,*truth.ravel(),*measured.ravel(),*valid.astype(int)])
  return ForcePacket(clock,measured,valid)
 def save(self,path):
  import csv
  n=(len(self.rows[0])-1)//7 if self.rows else 0
  header=['物理时间_秒']
  for kind in ['仿真真值','模拟测量']:
   header += [f'吊点{i+1}{kind}受力{a}_牛' for i in range(n) for a in 'XYZ']
  header += [f'吊点{i+1}测量有效_布尔' for i in range(n)]
  with open(path,'w',encoding='utf-8-sig',newline='') as f:
   w=csv.writer(f);w.writerow(header);w.writerows(self.rows)
