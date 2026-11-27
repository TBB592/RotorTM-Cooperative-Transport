import sys,unittest
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parents[1]));import project_paths
from attitude_rate_feedforward import AttitudeRateReference
class RateReferenceTests(unittest.TestCase):
 def test_tracks_constant_desired_angular_velocity_causally(self):
  f=AttitudeRateReference(tau=.1,limit=.5)
  for k in range(101):v=f.update(Rotation.from_rotvec([0,0,.2*k*.01]).as_matrix(),k*.01)
  np.testing.assert_allclose(v,[0,0,.2],atol=1e-5)
 def test_static_reference_has_zero_rate(self):
  f=AttitudeRateReference();R=Rotation.from_rotvec([.2,.1,0]).as_matrix()
  for k in range(20):np.testing.assert_allclose(f.update(R,k*.01),0,atol=1e-12)
 def test_limits_command_noise_and_does_not_double_update_same_clock(self):
  f=AttitudeRateReference(limit=.5);f.update(np.eye(3),0);R=Rotation.from_rotvec([1.,0,0]).as_matrix();v=f.update(R,.01);self.assertLessEqual(np.linalg.norm(v),.50000001);np.testing.assert_allclose(f.update(R,.01),v)
if __name__=='__main__':unittest.main()
