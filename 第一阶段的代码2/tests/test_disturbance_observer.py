import unittest
import numpy as np
from project_paths import ROOT
from disturbance_observer import ForceBiasObserver
class ObserverTests(unittest.TestCase):
    def test_velocity_innovation_recovers_constant_force_without_truth_parameters(self):
        o=ForceBiasObserver(tau=.2,limit=3.)
        G=np.eye(3)/3.2
        for k in range(200):o.update(np.array([0,0,-2.06])/3.2-G@o.value,G,.01)
        np.testing.assert_allclose(o.value,[0,0,-2.06],atol=.001)
    def test_bound_is_explicit_and_invalid_data_rejected(self):
        o=ForceBiasObserver(tau=.2,limit=3.)
        for k in range(100):o.update([0,0,100],np.eye(3),.01)
        self.assertEqual(o.value[2],3.)
        with self.assertRaises(ValueError):o.update([0,np.nan,0],np.eye(3),.01)
