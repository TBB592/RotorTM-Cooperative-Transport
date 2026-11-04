import sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rotor_tm_sim/src/rotor_tm_sim'))
from cable_geometry import cable_marker_segments
class HonestRopeDisplayTests(unittest.TestCase):
 def test_slack_shape_is_explicitly_unresolved(self):
  a=np.array([0.,0.,.05]);b=np.array([.65,0,.08])
  segments,resolved=cable_marker_segments(np.array([a,b]),np.array([0.]))
  self.assertFalse(resolved);self.assertGreater(len(segments),1)
  for left,right in segments:
   for p in [left,right]:self.assertLess(np.linalg.norm(np.cross(p-a,b-a)),1e-12)
 def test_taut_link_uses_actual_endpoints(self):
  p=np.array([[0.,0.,1.],[.2,0.,2.]])
  segments,resolved=cable_marker_segments(p,np.array([1.]))
  self.assertTrue(resolved);self.assertEqual(len(segments),1);np.testing.assert_array_equal(segments[0],p)
if __name__=='__main__':unittest.main()