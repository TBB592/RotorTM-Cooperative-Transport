import sys,unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
r=Path(__file__).resolve().parents[1];sys.path.insert(0,str(r));import project_paths
from native_inner_force import NativeInnerForceModel,InnerAwareAllocator
from norm_allocation import NormAllocator
from constrained_allocation import wrench_matrix
class InnerForceTests(unittest.TestCase):
 def test_includes_cable_damping_and_centripetal_force(self):
  u=[SimpleNamespace(mass=65.,l=5.,Kxi=4*np.eye(3),Kw=4*np.eye(3))];xi=np.array([0.,0.,-1.]);qd={0:dict(xi=xi[:,None],xidot=np.array([[.1],[0],[0]]),xixiT=np.outer(xi,xi),rot=np.eye(3))}
  m=NativeInnerForceModel.from_feedback(qd,np.array([[0.],[0.],[9.81]]),u)
  np.testing.assert_allclose(m.vectors([[0,0,150]]),[[130,0,784.4]],atol=1e-9);np.testing.assert_allclose(m.projected([[0,0,150]]),[784.4])
 def test_allocator_uses_final_force_mapping_not_old_bias(self):
  rho=np.array([[1.,-.5,-.5],[0,.866,-.866],[.5,.5,.5]]);A=wrench_matrix(np.eye(3),rho);mu=np.tile([0.,0.,150.],(3,1));q=mu/150
  model=NativeInnerForceModel(np.tile(np.eye(3),(3,1,1)),np.zeros((3,3,3)),np.tile([0.,0.,900.],(3,1)),np.tile([0.,0.,1.],(3,1)))
  v=NormAllocator().solve(A,A@mu.ravel(),np.tile([0.,0.,637.65],(3,1)),[931.95]*3,mu,q,force_model=model)
  self.assertLessEqual(np.linalg.norm(model.vectors(v['mu']),axis=1).max(),.98*931.95+1e-4);self.assertGreater(np.linalg.norm(v['residual']),100);self.assertLess(v['violation'],1e-4)
 def test_inner_allocator_requires_current_feedback_context(self):
  with self.assertRaisesRegex(ValueError,'context'):InnerAwareAllocator().solve(None,None,None,None,None,None)
try:import geometry_msgs;NATIVE=True
except ImportError:NATIVE=False
@unittest.skipUnless(NATIVE,'Native ROS environment required')
class NativeParityTests(unittest.TestCase):
 def test_matches_pinned_native_controller_at_random_feedback_states(self):
  from synchronous_transport import load_parameters
  from rotor_tm_control.controller import controller
  from scipy.spatial.transform import Rotation
  p,u=load_parameters(r/'参数设置/重载张开队形研究配置/profile.json');rng=np.random.default_rng(41021)
  for _ in range(12):
   qd={};mu=rng.normal(size=(3,3))*30+[0,0,150];attach=rng.normal(size=(3,3))*.2+np.array([[0],[0],[9.81]])
   for i in range(3):
    xi=rng.normal(size=3);xi/=np.linalg.norm(xi);v=rng.normal(size=3)*.1;v-=xi*(xi@v)
    qd[i]=dict(xi=xi[:,None],xidot=v[:,None],xixiT=np.outer(xi,xi),rot=Rotation.from_rotvec(rng.normal(size=3)*.1).as_matrix(),omega=rng.normal(size=(3,1))*.05,yaw_des=0.,yawdot_des=0.,mu_des=mu[i,:,None],attach_accel=attach[:,i:i+1])
   model=NativeInnerForceModel.from_feedback(qd,attach,u);actual=[float(controller().cooperative_attitude_controller(qd,i,u[i])[0].item()) for i in range(3)]
   np.testing.assert_allclose(model.projected(mu),actual,rtol=1e-11,atol=1e-8)
if __name__=='__main__':unittest.main()
