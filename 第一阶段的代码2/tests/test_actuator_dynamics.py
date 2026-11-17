import sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]));import project_paths
from actuator_dynamics import AggregateActuators
class ActuatorTests(unittest.TestCase):
 def test_lag_analytic_and_limits(self):
  a=AggregateActuators([100.],[[2,3,4]],tau=.05,force_rate=1e6,moment_rate=1e6)
  f,m=a.step([200.],[[10,0,0]],.01)
  self.assertAlmostEqual(f[0],100*(1-np.exp(-.2)));self.assertLess(m[0,0],2.)
 def test_lag_is_not_saturation(self):
  a=AggregateActuators([100.],[[2,3,4]],tau=.05);a.step([50.],[[1,0,0]],.01);self.assertFalse(a.saturated)
  a.step([200.],[[1,0,0]],.01);self.assertTrue(a.saturated)
 def test_rate_and_nonfinite(self):
  a=AggregateActuators([100.],[[2,3,4]],tau=0.,force_rate=10.,moment_rate=10.)
  f,m=a.step([100.],[[2,0,0]],.01);self.assertAlmostEqual(f[0],.1);self.assertAlmostEqual(m[0,0],.1)
  with self.assertRaises(ValueError):a.step([float('nan')],[[0,0,0]],.01)
if __name__=='__main__':unittest.main()
