import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import project_paths
from mountain_sensitivity import CASES
from large_mountain_ground_cycle import ROUTE, FEEDBACK_CONFIG


class StressTests(unittest.TestCase):
    def test_true_parameters_are_separate_and_inertia_scales_with_mass(self):
        nominal = SimpleNamespace(mass=45., I=np.diag([37.5,63.75,93.75]),
                                  cable_length=np.full(3, 5.))
        actual = CASES['combined'].plant(nominal)
        self.assertAlmostEqual(actual.mass, 47.25)
        np.testing.assert_allclose(actual.I, 1.05*nominal.I)
        np.testing.assert_allclose(actual.cable_length, [5.05,5.,5.])
        self.assertEqual(nominal.mass, 45.)
        np.testing.assert_array_equal(nominal.cable_length, [5.]*3)
        np.testing.assert_array_equal(nominal.I, np.diag([37.5,63.75,93.75]))

    def test_wind_seed_pairing_and_fixed_limits(self):
        for name, case in CASES.items():
            route = json.loads(ROUTE.read_text(encoding='utf-8'))
            sensors = json.loads(FEEDBACK_CONFIG.read_text(encoding='utf-8'))
            case.configure(route, sensors, 6300)
            self.assertEqual(route['廊道扰动']['随机阵风']['种子'], 7241 if name=='nominal' else 9300)
            self.assertEqual(sensors['执行器']['时间常数_秒'], .06 if case.slow else .05)
            self.assertEqual(sensors['执行器']['推力变化率_牛每秒'], 3000.)
            self.assertEqual(sensors['执行器']['力矩变化率_牛米每秒'], 1000.)

    def test_noisy_tension_is_nonnegative_and_does_not_replace_truth(self):
        truth = np.array([0., 50., 100.])
        first = CASES['load_cell'].sense(truth, np.random.default_rng(35))
        second = CASES['combined'].sense(truth, np.random.default_rng(35))
        np.testing.assert_array_equal(first, second)
        np.testing.assert_array_equal(truth, [0., 50., 100.])
        self.assertTrue(np.all(first >= 0.))
        self.assertFalse(np.array_equal(truth, first))
