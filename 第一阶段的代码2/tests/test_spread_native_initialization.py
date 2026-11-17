import sys,unittest
from pathlib import Path
r=Path(__file__).resolve().parents[1];sys.path.insert(0,str(r));import project_paths
try:
 import geometry_msgs
 AVAILABLE=True
except ImportError:AVAILABLE=False
@unittest.skipUnless(AVAILABLE,'ROS messages required')
class NativeSpreadTests(unittest.TestCase):
 def test_filtered_baseline_retains_spread_without_integral(self):
  import numpy as np
  from types import SimpleNamespace
  from synchronous_transport import load_parameters,UpstreamPlant,ControlPolicy
  p,u=load_parameters(r/'参数设置/重载张开队形研究配置/profile.json');plant=UpstreamPlant(p,u)
  policy=ControlPolicy('spread_filtered',p,u,delayed=True,local_imu=True)
  self.assertIsNotNone(policy.filter)
  mission=SimpleNamespace(sample=lambda t:(np.zeros(3),np.zeros(3),np.zeros(3),np.zeros(3)))
  policy.command(plant.state.copy(),mission,0.,0)
  self.assertGreater(np.linalg.norm(policy.last_mu[:,:2]),1.)
  np.testing.assert_allclose(policy.integral.value,0.)
  self.assertIsNone(ControlPolicy('spread_filtered',p,u,delayed=False).filter)
 def test_effective_length_and_hover_equilibrium(self):
  import numpy as np
  from synchronous_transport import load_parameters,UpstreamPlant
  p,u=load_parameters(r/'参数设置/重载张开队形研究配置/profile.json');a=UpstreamPlant(p,u)
  np.testing.assert_allclose(p.cable_length,5.);self.assertTrue(all(v.l==5 for v in u))
  for i in range(3):self.assertAlmostEqual(np.linalg.norm(a.state[13*(i+1):13*(i+1)+3]-p.rho_vec_list[:,i]),5.)
  self.assertLess(np.max(np.abs(a.derivative(0,a.state))),1e-10)
if __name__=='__main__':unittest.main()
