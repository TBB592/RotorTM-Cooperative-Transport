import sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rotor_tm_sim/src/rotor_tm_sim'))
from stage1_support import add_point_ballast,MeasurementChannel,smooth_handover
class CompletionTests(unittest.TestCase):
 def test_ballast_conserves_first_moment_and_world_anchors(self):
  a=np.array([[-.2,-.2,0],[.4,0,0],[-.2,.2,0]])
  m,c,I,rho,offset=add_point_ballast(2.,np.diag([1.,2.,3.]),a,.5,[.3,0,0])
  self.assertAlmostEqual(m,2.5);np.testing.assert_allclose(c,[.06,0,0])
  np.testing.assert_allclose(c+rho,a);np.testing.assert_allclose(c+offset,[0,0,0])
  np.testing.assert_allclose(I,np.diag([1.,2.036,3.036]))
 def test_invalid_ballast_rejected(self):
  with self.assertRaises(ValueError):add_point_ballast(1,np.eye(3),np.zeros((3,3)),-1,[0,0,0])
 def test_zero_channel_preserves_input_and_does_not_mutate(self):
  b=np.zeros((4,13));b[:,6]=1;f=np.ones((3,3));q=MeasurementChannel()
  stamp,x,y=q.sample(1,b,f);self.assertEqual(stamp,1);np.testing.assert_array_equal(x,b)
  x[0,0]=99;self.assertEqual(b[0,0],0)
 def test_delay_uses_old_sample_and_stamp(self):
  q=MeasurementChannel(delay_s=.02);b=np.zeros((4,13));b[:,6]=1;f=np.ones((3,3))
  for k in range(6):
   b[:,0]=k;stamp,x,y=q.sample(k*.01,b,f)
  self.assertAlmostEqual(stamp,.03);self.assertEqual(x[0,0],3)
 def test_seeded_noise_reproducible_quaternions_normalized(self):
  a=MeasurementChannel(seed=3,position_std=.002,attitude_std=.001,force_std=.01)
  c=MeasurementChannel(seed=3,position_std=.002,attitude_std=.001,force_std=.01)
  b=np.zeros((4,13));b[:,6]=1;f=np.zeros((3,3))
  _,x,y=a.sample(0,b,f);_,z,w=c.sample(0,b,f)
  np.testing.assert_array_equal(x,z);np.testing.assert_array_equal(y,w)
  self.assertGreater(np.linalg.norm(x[:,:3]),0);np.testing.assert_allclose(np.linalg.norm(x[:,6:10],axis=1),1)
 def test_handover_endpoints_midpoint_and_no_input_mutation(self):
  a=np.array([3.,4.]);b=np.array([1.,2.])
  np.testing.assert_array_equal(smooth_handover(a,b,0,2),a)
  np.testing.assert_array_equal(smooth_handover(a,b,2,2),b)
  np.testing.assert_allclose(smooth_handover(a,b,1,2),[2,3])
  np.testing.assert_array_equal(a,[3,4])
