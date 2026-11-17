import sys,unittest
from pathlib import Path
import numpy as np
r=Path(__file__).resolve().parents[1];sys.path.insert(0,str(r));import project_paths
try:import geometry_msgs;AVAILABLE=True
except ImportError:AVAILABLE=False
@unittest.skipUnless(AVAILABLE,'ROS native model required')
class WrenchAdapterTests(unittest.TestCase):
 def test_rotated_formation_balance(self):
  from native_wrench import physical_to_native_wrench
  from synchronous_transport import load_parameters,UpstreamPlant
  from rotor_tm_utils import utilslib
  from scipy.spatial.transform import Rotation
  p,u=load_parameters(r/'参数设置/重载张开队形研究配置/profile.json');plant=UpstreamPlant(p,u);x=plant.state.copy()
  turn=Rotation.from_euler('xyz',[.15,-.1,.6]);A=turn.as_matrix()
  for i in range(4):
   k=13*i;x[k:k+3]=A@x[k:k+3];old=Rotation.from_quat(x[k+6:k+10][[1,2,3,0]]);x[k+6:k+10]=(turn*old).as_quat()[[3,0,1,2]];x[k+3:k+6]=[1.,-.3,.2]
  f=np.array([4.,-2.,3.]);m=np.array([.3,-.2,.1]);plant.model.physical_payload_wrench=(f,m);dx=plant.integration.consistent_rhs(0,x);forces=[]
  for i,v in enumerate(u):
   k=13*(i+1);forces.append(utilslib.QuatToRot(x[k+6:k+10])@np.array([0,0,plant.model.uav_F[i]])-v.mass*(dx[k+3:k+6]+[0,0,v.grav]))
  np.testing.assert_allclose(p.mass*(dx[3:6]+[0,0,p.grav])-np.sum(forces,axis=0),f,atol=1e-8)
  np.testing.assert_allclose(p.I@dx[10:13]-sum(np.cross(p.rho_vec_list[:,i],A.T@force) for i,force in enumerate(forces)),m,atol=1e-8)
 def test_physical_force_and_torque_close_newton_euler_balance(self):
  from native_wrench import physical_to_native_wrench
  from synchronous_transport import load_parameters,UpstreamPlant
  from rotor_tm_utils import utilslib
  p,u=load_parameters(r/'参数设置/重载张开队形研究配置/profile.json');plant=UpstreamPlant(p,u);x=plant.state.copy();R=utilslib.QuatToRot(x[6:10])
  for f,m in [(np.zeros(3),np.zeros(3)),(np.array([0.,10.,0.]),np.array([1.,0.,0.])),(np.array([4.,-2.,3.]),np.array([.3,-.2,.1]))]:
   plant.model.ext_force,plant.model.ext_torque=physical_to_native_wrench(plant,f,m)
   dx=plant.integration.consistent_rhs(0,x);cables=[]
   for i,v in enumerate(u):
    k=13*(i+1);Ri=utilslib.QuatToRot(x[k+6:k+10]);cables.append(Ri@np.array([0,0,plant.model.uav_F[i]])-v.mass*(dx[k+3:k+6]+[0,0,v.grav]))
   residual=p.mass*(dx[3:6]+[0,0,p.grav])-np.sum(cables,axis=0)-f
   torque=p.I@dx[10:13]+np.cross(x[10:13],p.I@x[10:13])-sum(np.cross(p.rho_vec_list[:,i],R.T@force) for i,force in enumerate(cables))-m
   np.testing.assert_allclose(residual,0,atol=1e-8);np.testing.assert_allclose(torque,0,atol=1e-8)
if __name__=='__main__':unittest.main()
