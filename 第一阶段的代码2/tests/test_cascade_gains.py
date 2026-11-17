import unittest
import numpy as np
from project_paths import source_file
from cascade_design import attitude_gains
class CascadeDesignTests(unittest.TestCase):
    def test_bandwidth_is_below_rope_loop_and_uses_inertia(self):
        K,D,wn=attitude_gains(np.diag([.04,.05,.07]),16.)
        self.assertEqual(wn,1.)
        np.testing.assert_allclose(K,[.04,.05,.07])
        np.testing.assert_allclose(D,[.08,.1,.14])
    def test_no_silent_nonphysical_gain_design(self):
        with self.assertRaises(ValueError):attitude_gains(np.diag([.04,.05,.07]),-1)
