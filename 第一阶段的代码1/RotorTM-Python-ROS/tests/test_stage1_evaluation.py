import sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'experiments/stage1'))
from evaluate_completion import duration_over_limit,final_hold_pass
class EvaluationTests(unittest.TestCase):
 def test_duration_uses_time_not_number_of_samples(self):
  self.assertAlmostEqual(duration_over_limit([0,.1,.4,1],[False,True,False,False]),.3)
 def test_final_hold_requires_full_coverage_and_all_samples(self):
  t=np.linspace(63,68,501);e=np.zeros(len(t));v=e.copy()
  self.assertTrue(final_hold_pass(t,e,v));e[20]=.1
  self.assertFalse(final_hold_pass(t,e,v));self.assertFalse(final_hold_pass(t[:20],e[:20],v[:20]))
 def test_nan_never_passes(self):
  t=np.linspace(63,68,501);e=np.zeros(len(t));e[10]=float('nan')
  self.assertFalse(final_hold_pass(t,e,np.zeros(len(t))))
