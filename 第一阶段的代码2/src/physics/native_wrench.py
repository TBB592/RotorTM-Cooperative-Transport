"""Convert physical payload wrench to native additive acceleration fields.

Does not edit upstream EOM. Coordinates: world force, payload-body torque.
Native fields add f/mL and inv(I)*tau after solving coupled accelerations;
using physical wrench directly there omits the constrained UAV added mass.
"""
import numpy as np

def physical_to_native_wrench(plant,force,torque,state=None,air=None):
 from rotor_tm_utils import utilslib
 m=plant.model;p=m.pl_params;x=plant.state if state is None else state;R=utilslib.QuatToRot(x[6:10])
 force=np.asarray(force,float);torque=np.asarray(torque,float)
 if force.shape!=(3,) or torque.shape!=(3,) or not np.isfinite(np.r_[force,torque]).all():raise ValueError('外力与力矩必须为有限三维量')
 if air is None and not np.any(force) and not np.any(torque):return force.copy(),torque.copy()
 if air is not None:
  if air.shape!=(len(m.uav_params),3) or not np.isfinite(air).all():raise ValueError('机体外力无效')
  # An external UAV force parallel to a taut cable enters the coupled
  # load solve at the anchor. Its transverse part acts on the UAV only.
  transverse=air.copy()
 ML=p.mass*np.eye(3);C=np.zeros((3,3));E=np.zeros((3,3))
 for i,u in enumerate(m.uav_params):
  if m.cable_is_slack[i]:continue
  rho=p.rho_vec_list[:,i];d=x[:3]+R@rho-x[13*(i+1):13*(i+1)+3];length=np.linalg.norm(d)
  if length<1e-10:raise ValueError('绳方向退化，不能换算外力')
  q=d/length;qq=np.outer(q,q);a,b,c=rho;hat=np.array([[0,-c,b],[c,0,-a],[-b,a,0]])
  if air is not None:
   parallel=qq@air[i]
   force=force+parallel
   torque=torque+hat@R.T@parallel
   transverse[i]-=parallel
  ML+=u.mass*qq;Ci=u.mass*hat@R.T@qq;C+=Ci;E+=Ci@R@hat
 mass=np.block([[ML,C.T],[C,p.I-E]])
 acceleration=np.linalg.solve(mass,np.r_[force,torque])
 # Native linear acceleration also includes inv(ML)*D*angular_acceleration, D=-C.T.
 if air is not None:
  m.air_acceleration=transverse/np.array([u.mass for u in m.uav_params])[:,None]
 return p.mass*(acceleration[:3]+np.linalg.solve(ML,C.T@acceleration[3:])),p.I@acceleration[3:]
