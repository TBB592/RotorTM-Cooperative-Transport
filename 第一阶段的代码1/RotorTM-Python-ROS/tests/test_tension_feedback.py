import sys, unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rotor_tm_control/src/rotor_tm_control'))
from tension_feedback import TensionFeedback
class TensionTests(unittest.TestCase):
 def test_low_tension_increases_outward_force(self):
  f=TensionFeedback();f.update([0,0,-.5],1,10)
  np.testing.assert_allclose(f.correction([0,0,-1],[0,0,1],10),[0,0,.15])
 def test_high_tension_reduces_outward_force(self):
  f=TensionFeedback();f.update([0,0,-1.5],1,10)
  np.testing.assert_allclose(f.correction([0,0,-1],[0,0,1],10),[0,0,-.15])
 def test_limit_and_zero_error(self):
  f=TensionFeedback();f.update([0,0,-1],1,10)
  np.testing.assert_allclose(f.correction([0,0,-1],[0,0,1],10),0)
  self.assertAlmostEqual(np.linalg.norm(f.correction([0,0,-1],[0,0,20],10)),.25)
 def test_missing_stale_disabled(self):
  f=TensionFeedback();np.testing.assert_allclose(f.correction([0,0,-1],[0,0,1],0),0)
  f.update([0,0,-.5],1,10)
  np.testing.assert_allclose(f.correction([0,0,-1],[0,0,1],10.3),0)
  np.testing.assert_allclose(f.correction([0,0,-1],[0,0,1],10,False),0)
 def test_reject_invalid_and_old_measurement(self):
  f=TensionFeedback();self.assertFalse(f.update([0,0,float('nan')],1,10));self.assertFalse(f.update([0,0,-1],1,10,'body'))
  self.assertTrue(f.update([0,0,-1],2,10));self.assertFalse(f.update([0,0,-9],1,10));self.assertEqual(f.filtered,1)
 def test_filter_uses_simulation_time(self):
  f=TensionFeedback(tau=.05);f.update([0,0,0],1,10);f.update([0,0,-2],1.05,10.1)
  self.assertAlmostEqual(f.filtered,1)
if __name__=='__main__':unittest.main()
