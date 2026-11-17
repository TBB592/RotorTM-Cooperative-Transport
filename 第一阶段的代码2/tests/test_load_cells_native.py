import unittest,sys
from pathlib import Path
import numpy as np
r=Path(__file__).resolve().parents[1];sys.path.insert(0,str(r));import project_paths
try:import geometry_msgs;AVAILABLE=True
except ImportError:AVAILABLE=False
@unittest.skipUnless(AVAILABLE,'Native ROS environment required')
class NativeLoadCellTests(unittest.TestCase):
 def test_balance_and_control_connection(self):
  from synchronous_transport import load_parameters,UpstreamPlant,ControlPolicy
  from force_measurements import SimulatedLoadCells,ForcePacket
  p,u=load_parameters(r/'参数设置/重载张开队形研究配置/profile.json');plant=UpstreamPlant(p,u)
  sensor=SimulatedLoadCells();packet=sensor.sample(plant,0.)
  self.assertTrue(packet.valid.all());self.assertFalse(packet.forces.flags.writeable)
  np.testing.assert_allclose(packet.forces.sum(axis=0),[0,0,p.mass*p.grav],atol=1e-7)
  class Hold:
   def sample(self,t):return [np.zeros(3) for _ in range(4)]
  base=ControlPolicy('spread_integral',p,u);candidate=ControlPolicy('spread_force',p,u)
  f,_=base.command(plant.state.copy(),Hold(),0.,0)
  same,_=candidate.command(plant.state.copy(),Hold(),0.,0,None)
  np.testing.assert_allclose(f,same,atol=1e-10)
  candidate=ControlPolicy('spread_force',p,u)
  changed,_=candidate.command(plant.state.copy(),Hold(),0.,0,ForcePacket(0.,packet.forces*.8,packet.valid))
  self.assertGreater(np.linalg.norm(changed-f),.1)
 def test_sensor_fault_validity(self):
  from synchronous_transport import load_parameters,UpstreamPlant
  from force_measurements import SimulatedLoadCells
  p,u=load_parameters(r/'参数设置/重载张开队形研究配置/profile.json');plant=UpstreamPlant(p,u)
  self.assertFalse(SimulatedLoadCells(range_newtons=1.).sample(plant,0.).valid.any())
  plant.model.cable_is_slack[0]=1
  self.assertFalse(SimulatedLoadCells().sample(plant,0.).valid[0])
if __name__=='__main__':unittest.main()
