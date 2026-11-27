import sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]));import project_paths
from basic_transport import BasicMission
class BasicSmoothReferenceTests(unittest.TestCase):
 def test_quintic_default_is_preserved(self):
  m=BasicMission();self.assertEqual(m.duration,12.);self.assertAlmostEqual(m.sample(1.)[0][0],.103515625);self.assertAlmostEqual(m.sample(2.)[1][0],.46875)
 def test_seventh_same_waypoints_and_duration(self):
  m=BasicMission(polynomial_order=7);self.assertEqual(m.duration,12.)
  for t,x in [(0,0),(2,.5),(4,1),(6,.5),(8,0),(12,0)]:self.assertAlmostEqual(m.sample(t)[0][0],x,places=10)
  self.assertAlmostEqual(m.sample(1.)[0][0],.070556640625);self.assertEqual(m.summary()['时间缩放阶数'],7)
 def test_jerk_is_continuous_at_start_turn_stop(self):
  m=BasicMission(polynomial_order=7)
  for t in [0.,4.,8.]:
   self.assertLess(np.linalg.norm(m.sample(t-1e-7)[3]-m.sample(t+1e-7)[3]),1e-5)
 def test_derivatives_match_reference_without_changing_state(self):
  m=BasicMission(polynomial_order=7);h=1e-5
  for t in [.8,2.2,5.3,7.1]:
   for order in range(3):np.testing.assert_allclose((m.sample(t+h)[order]-m.sample(t-h)[order])/(2*h),m.sample(t)[order+1],rtol=1e-5,atol=1e-7)
 def test_rejects_unsupported_order(self):
  with self.assertRaises(ValueError):BasicMission(polynomial_order=6)
if __name__=='__main__':unittest.main()
