import sys,unittest
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'rotor_tm_sim/src/rotor_tm_sim'),str(ROOT/'experiments/stage1')]
from model_factory import model
from ground_takeoff import initialize_ground,TakeoffController,TakeoffParameters
class TakeoffAuditTests(unittest.TestCase):
 def make(self):
  m=model();initialize_ground(m);return m,TakeoffController(m)
 def test_plan_replaces_30_second_wait_and_has_soft_capture(self):
  m,c=self.make();self.assertLess(c.total_duration,20);self.assertGreater(c.total_duration,3)
  self.assertIn('soft_tension',c.phase_names)
 def test_controller_cannot_announce_success_for_ground_payload(self):
  m,c=self.make();self.assertFalse(c.ready(c.total_duration+10))
 def test_reference_is_continuous_and_preserves_formation_span(self):
  m,c=self.make()
  for t in c.boundaries[:-1]:
   a=c.reference(t-1e-6);b=c.reference(t+1e-6)
   for x,y in zip(a,b):np.testing.assert_allclose(x,y,atol=2e-5)
  for t in np.linspace(c.boundaries[-2],c.boundaries[-1],21):
   target,_,_=c.reference(t);anchor=np.array([0.,0.,c.target_height])+m.rho
   d=np.linalg.norm(target-anchor,axis=1)
   self.assertTrue(np.all(d>=m.lengths));self.assertTrue(np.all(d<m.lengths*1.01))
 def test_controller_reference_does_not_write_physical_state(self):
  m,c=self.make();before=m.state.copy()
  for t in [0,3,6,10]:c.commands(t)
  np.testing.assert_array_equal(before,m.state)
 def test_nominal_controller_mass_is_not_updated_with_hidden_plant_mass(self):
  m,c=self.make();nominal=c.nominal_masses.copy();m.body_masses[0]*=1.2
  np.testing.assert_array_equal(c.nominal_masses,nominal)
 def test_invalid_motion_limits_rejected(self):
  with self.assertRaises(ValueError):TakeoffParameters(lift_speed=0)
if __name__=='__main__':unittest.main()