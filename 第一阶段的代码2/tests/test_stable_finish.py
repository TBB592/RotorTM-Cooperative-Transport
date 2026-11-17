import unittest,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]));import project_paths
from stable_finish import StableFinish
class FinishTests(unittest.TestCase):
 def test_requires_full_continuous_window(self):
  c=StableFinish()
  for i in range(300):self.assertFalse(c.update(i*.01,.01,1.,.01))
  self.assertTrue(c.update(3.,.01,1.,.01))
 def test_motion_or_missing_sample_resets(self):
  c=StableFinish();c.update(0,.01,1.,.01);self.assertFalse(c.update(4,.01,1.,.01));self.assertFalse(c.update(4.01,.01,1.,.1));self.assertFalse(c.update(4.02,.01,1.,.01))
if __name__=='__main__':unittest.main()
