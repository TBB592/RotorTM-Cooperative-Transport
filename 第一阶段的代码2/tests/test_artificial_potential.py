import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import project_paths
from artificial_potential import plan_apf
from route_planning import segment_clear


class ArtificialPotentialTests(unittest.TestCase):
    def plan(self, obstacles, step=.25):
        return plan_apf([0, 0], [10, 0], obstacles, envelope=.2,
                        bounds=[-2, -4, 12, 4], step=step, influence=2.)

    def test_offset_circle_can_be_bypassed(self):
        obstacles = [(5., .6, 1.)]
        result = self.plan(obstacles)
        self.assertTrue(result.reached, result.reason)
        self.assertLess(np.min(result.path[:, 1]), -.6)
        np.testing.assert_allclose(result.path[-1], [10, 0])
        self.assertTrue(all(segment_clear(a, b, obstacles, .2)
                            for a, b in zip(result.path[:-1], result.path[1:])))

    def test_symmetric_circle_exposes_local_minimum(self):
        result = self.plan([(5., 0., 1.)])
        self.assertFalse(result.reached)
        self.assertEqual(result.reason, '局部停滞')
        self.assertLess(result.path[-1, 0], 5.)

    def test_large_step_cannot_tunnel_through_obstacle(self):
        obstacles = [(5., 0., 1.)]
        result = self.plan(obstacles, step=9.)
        self.assertFalse(result.reached)
        self.assertGreater(len(result.path), 1)
        self.assertTrue(all(segment_clear(a, b, obstacles, .2)
                            for a, b in zip(result.path[:-1], result.path[1:])))

    def test_extra_geometry_gate_uses_entire_segment(self):
        def clear(a, b):
            return not (min(a[0], b[0]) <= 3. <= max(a[0], b[0]))

        result = plan_apf([0, 0], [10, 0], [], envelope=0.,
                          bounds=[-2, -4, 12, 4], step=4., influence=2.,
                          extra_clear=clear)
        self.assertFalse(result.reached)
        self.assertLess(result.path[-1, 0], 3.)

    def test_unsafe_endpoint_is_explicit(self):
        result = self.plan([(0., 0., 1.)])
        self.assertFalse(result.reached)
        self.assertEqual(result.reason, '起终点不满足净空')
        self.assertEqual(len(result.path), 0)


if __name__ == '__main__':
    unittest.main()
