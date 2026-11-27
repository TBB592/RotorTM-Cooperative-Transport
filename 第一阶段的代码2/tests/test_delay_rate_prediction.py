import sys
import unittest
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
from control_candidates import DelayedStateFilter

class ConstantRatePredictionTests(unittest.TestCase):
 def test_rate_mode_does_not_turn_a_sample_difference_into_acceleration(self):
  receiver=DelayedStateFilter(dt=.01,delay=.04,attitude_prediction='constant_rate')
  frame=np.zeros(13);frame[6]=1.
  receiver.update(frame)
  frame[12]=.2
  out=receiver.update(frame)
  np.testing.assert_allclose(out[10:13],[0,0,.2])
  np.testing.assert_allclose(Rotation.from_quat(out[[7,8,9,6]]).as_rotvec(),[0,0,.008])
  np.testing.assert_allclose(frame[6:10],[1,0,0,0])

if __name__=='__main__':
 unittest.main()
