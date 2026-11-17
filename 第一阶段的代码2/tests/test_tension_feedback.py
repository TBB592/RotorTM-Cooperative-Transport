import unittest,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]));import project_paths
from force_measurements import ForcePacket
from tension_feedback import TensionFeedback
class ForceFeedbackTests(unittest.TestCase):
 def test_zero_error(self):
  c=TensionFeedback(1);mu=np.array([[0.,0.,100.]])
  np.testing.assert_array_equal(c.correct(mu,[[0,0,1]],ForcePacket(1,mu,[True]),1),mu)
 def test_direction_and_rate(self):
  c=TensionFeedback(1);mu=np.array([[30.,0.,100.]])
  y=c.correct(mu,[[0,0,1]],ForcePacket(1,[[0,0,0]],[True]),1)
  np.testing.assert_allclose(np.cross(y[0],mu[0]),0,atol=1e-10)
  self.assertAlmostEqual(y[0,2]-100,1.)
 def test_faults_fall_back(self):
  mu=np.array([[0.,0.,100.]])
  for stamp,valid,f in [(0,True,0),(2,True,0),(1,False,0),(1,True,float('nan'))]:
   c=TensionFeedback(1);np.testing.assert_array_equal(c.correct(mu,[[0,0,1]],ForcePacket(stamp,[[0,0,f]],[valid]),1),mu)
 def test_limit(self):
  c=TensionFeedback(1);mu=np.array([[0.,0.,100.]])
  for j in range(100): y=c.correct(mu,[[0,0,1]],ForcePacket(j*.01,[[0,0,0]],[True]),j*.01)
  self.assertLessEqual(abs(y[0,2]-100),10.000001)
if __name__=='__main__':unittest.main()
