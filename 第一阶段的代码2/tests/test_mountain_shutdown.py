"""Post-contact command profile and evidence validation."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import project_paths
from actuator_dynamics import AggregateActuators
from assess_mountain_validation import compare_prefix, terminal_metrics
from large_mountain_ground_cycle import CONTROLLER_DT, Motion, SHUTDOWN_DURATION


class ShutdownTests(unittest.TestCase):
    def test_profile_matches_duration_endpoints_and_integrated_scale(self):
        self.assertEqual(SHUTDOWN_DURATION, 1.5)
        curve = Motion(np.ones(1), np.zeros(1), SHUTDOWN_DURATION)
        time = np.linspace(0., SHUTDOWN_DURATION, 151)
        values = np.array([curve.sample(t)[0][0] for t in time])
        self.assertEqual(values[0], 1.)
        self.assertEqual(values[-1], 0.)
        self.assertTrue(np.all(np.diff(values) <= 0.))
        np.testing.assert_allclose(values+values[::-1], 1., atol=1e-12)
        self.assertAlmostEqual(float(values.sum()), float((1.-time/SHUTDOWN_DURATION).sum()))

    def test_quiet_tail_at_sixty_ms_uses_same_actuator_and_clock(self):
        # One aggregate channel with a fixed 400 N pre-fade input, not a flight trial.
        profile = Motion(np.ones(1), np.zeros(1), SHUTDOWN_DURATION)
        tail = []
        for smooth in (False, True):
            actuator = AggregateActuators([931.95], np.full((1, 3), 100.),
                                          tau=.06, initial_force=np.array([400.]))
            for i in range(201):
                t = i*CONTROLLER_DT
                factor = profile.sample(t)[0][0] if smooth else max(0., 1.-t/SHUTDOWN_DURATION)
                f, _ = actuator.step(np.array([400.*factor]), np.zeros((1, 3)), CONTROLLER_DT, t)
                self.assertFalse(actuator.saturated)
            tail.append(f[0])
        self.assertGreater(tail[0], .001)
        self.assertLess(tail[1], .001)

    def test_history_comparison_rejects_early_change(self):
        base = np.zeros((301, 36))
        base[:, 0] = np.arange(301)*CONTROLLER_DT
        base[50:200, 1] = 5
        base[200:, 1] = 6
        other = base.copy()
        other[150:, 24] = .002
        self.assertEqual(compare_prefix(base, other), 50)
        self.assertAlmostEqual(terminal_metrics(other)['末秒实际推力峰值_牛'], .002)
        other[42, 2] = .1
        with self.assertRaisesRegex(ValueError, '减推开始前'):
            compare_prefix(base, other)
