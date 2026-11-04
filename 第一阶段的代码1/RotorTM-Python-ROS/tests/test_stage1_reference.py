import sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rotor_tm_sim/src/rotor_tm_sim'))
from stage1_reference import mission_reference
from cable_geometry import cable_curve
class ReferenceTests(unittest.TestCase):
 def test_position_velocity_acceleration_continuity(self):
  for t in [10,20,28,34,42,48,74]:
   a=mission_reference(t-1e-7,[0,0,0]);b=mission_reference(t+1e-7,[0,0,0])
   for x,y in zip(a[1:],b[1:]):np.testing.assert_allclose(x,y,atol=1e-6)
 def test_ground_slack_visual_stays_above_plane_and_preserves_length(self):
  p=cable_curve([0,0,.05],[.65,0,.08],1.,ground=.005)
  self.assertGreaterEqual(p[:,2].min(),.005)
  self.assertAlmostEqual(np.linalg.norm(np.diff(p,axis=0),axis=1).sum(),1.,places=8)
if __name__=='__main__':unittest.main()
