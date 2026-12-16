"""Nominal, geometry-only take-up planning and paired-trial design."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import project_paths
from mountain_pickup import StagedPickup, approach_point
from run_mountain_pickup_pairs import HOLDOUT, key, trials


class PickupTests(unittest.TestCase):
    def setUp(self):
        self.start = np.array([[4., 0., .5], [0., 4., .5], [-4., 0., .5]])
        self.end = np.array([[3.5, 0., 11.], [0., 3.5, 11.], [-3.5, 0., 11.]])
        self.anchors = np.array([[1.4, 0., 1.], [0., 1.4, 1.], [-1.4, 0., 1.]])
        self.lengths = np.full(3, 5.)

    def test_nominal_spheres_and_monotone_path(self):
        motion = StagedPickup(self.start, self.end, self.anchors, self.lengths)
        self.assertEqual(motion.duration, 24.)
        self.assertEqual(motion.times, (0., 9., 15., 24.))
        np.testing.assert_array_equal(motion.sample(0.)[0], self.start)
        np.testing.assert_allclose(motion.sample(24.)[0], self.end)
        for t, length in [(9., 4.82), (15., 5.18)]:
            x, v, a = motion.sample(t)
            np.testing.assert_allclose(np.linalg.norm(x-self.anchors, axis=1), length)
            np.testing.assert_allclose(v, 0.)
            np.testing.assert_allclose(a, 0.)
            for left, right in zip(motion.sample(t-1e-5), motion.sample(t+1e-5)):
                np.testing.assert_allclose(left, right, atol=1e-8)
        positions = np.array([motion.sample(t)[0] for t in np.linspace(0., 24., 241)])
        np.testing.assert_allclose(np.cross(positions-self.start, self.end-self.start), 0., atol=1e-12)
        self.assertGreaterEqual(np.diff(positions[:, :, 2], axis=0).min(), -1e-12)

    def test_invalid_nominal_geometry_fails_before_execution(self):
        with self.assertRaisesRegex(ValueError, '数量'):
            StagedPickup(self.start, self.end, self.anchors, self.lengths[:2])
        with self.assertRaisesRegex(ValueError, '松绳'):
            approach_point(self.start, self.end, self.anchors, np.ones(3))
        with self.assertRaisesRegex(ValueError, '超出'):
            approach_point(self.start, self.end, self.anchors, np.full(3, 20.))

    def test_fixed_development_and_validation_cases(self):
        plan = trials()
        self.assertEqual(len({key(*p) for p in plan}), 26)
        self.assertEqual(len([p for p in plan if p[0] == 6100]), 6)
        self.assertEqual(HOLDOUT, tuple(range(6700, 6710)))
        for seed in HOLDOUT:
            self.assertEqual([p[1:] for p in plan if p[0] == seed],
                             [('combined', .002, 'direct'), ('combined', .002, 'staged')])

    def test_development_trials_never_fill_missing_holdout_pairs(self):
        from assess_mountain_pickup_pairs import LIFT_METRICS, METRICS, summary
        rows = [{'种子': n, '起吊轨迹': profile, '通过': n != 6701,
                 **{name: float(profile == 'direct') for name in (*METRICS, *LIFT_METRICS)}}
                for n in (6100, *HOLDOUT) for profile in ('direct', 'staged')]
        stats = summary(rows)
        self.assertEqual(stats['direct']['通过数'], 9)
        self.assertEqual(stats['双方均完成起吊的种子'], list(HOLDOUT))
        self.assertEqual(stats['起吊段全样本分段减连续']['最大单绳张力_牛']['每对差值'], [-1.]*10)
        self.assertEqual(stats['分段减连续']['最大单绳张力_牛']['每对差值'], [-1.]*9)
        with self.assertRaisesRegex(ValueError, '遗漏'):
            summary(rows[:-1])
