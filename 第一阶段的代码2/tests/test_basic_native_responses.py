import sys,unittest
from pathlib import Path
import numpy as np
r=Path(__file__).resolve().parents[1];sys.path.insert(0,str(r));import project_paths
try:import geometry_msgs;AVAILABLE=True
except ImportError:AVAILABLE=False
@unittest.skipUnless(AVAILABLE,'Native ROS environment required')
class BasicNativeResponseTests(unittest.TestCase):
 def test_eccentric_equilibrium(self):
  from synchronous_transport import load_parameters,UpstreamPlant
  from research_experiment import modify_parameters
  from force_measurements import SimulatedLoadCells
  p,u=load_parameters(r/'参数设置/重载张开队形研究配置/profile.json');modify_parameters(p,u,{'配重质量_千克':6.75,'配重位置_米':[.8,.3,0.]});plant=UpstreamPlant(p,u)
  dx=plant.integration.consistent_rhs(0.,plant.state)
  for i in range(4):np.testing.assert_allclose(dx[13*i+3:13*i+6],0,atol=1e-8)
  packet=SimulatedLoadCells().sample(plant,0.);np.testing.assert_allclose(packet.forces.sum(axis=0),[0,0,p.mass*p.grav],atol=1e-8)
 def test_single_native_vertical_responses(self):
  from native_basic_responses import response
  for loaded in [False,True]:
   a= response(loaded)
   self.assertLess(np.max(abs(a[-60:,1]-a[-60:,2])),.03);self.assertLess(np.max(abs(a[-60:,3])),.03)
if __name__=='__main__':unittest.main()
