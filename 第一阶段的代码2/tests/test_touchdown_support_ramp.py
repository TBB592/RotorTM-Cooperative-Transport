import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
from large_mountain_ground_cycle import TouchdownSupportRamp

class TouchdownRampTests(unittest.TestCase):
    def test_only_supported_vehicles_can_reduce_thrust_and_ramp_does_not_bounce(self):
        ramp=TouchdownSupportRamp(3,duration=.6,floor=.65)
        np.testing.assert_allclose(ramp.update(0.,[True,False,True],[True,True,False]),1.)
        np.testing.assert_allclose(ramp.update(.3,[False,False,True],[True,True,False]),[.825,1.,1.])
        np.testing.assert_allclose(ramp.update(.6,[True,True,True],[True,True,False]),[.65,1.,1.])
        np.testing.assert_allclose(ramp.update(1.2,[True,True,True],[True,True,False]),[.65,.65,1.])

if __name__=='__main__':
    unittest.main()
