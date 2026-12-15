from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import project_paths
from constrained_allocation import wrench_matrix
from large_ground_cycle import Motion
from mountain_formation import WrenchFormation, cable_forces
from spread_formation import hover_configuration


class WrenchFormationTests(unittest.TestCase):
    def setUp(self):
        self.rho = np.array([[1., -.5, -.5], [0., 1., -1.], [.5, .5, .5]])
        self.payload = SimpleNamespace(rho_vec_list=self.rho, mass=45., cable_length=np.full(3, 5.))
        self.hover, self.static = hover_configuration(self.rho, self.payload.cable_length,
                                                       45., [65.]*3, 25., 9.81)
        self.static[:, 2] -= 65.*9.81
        motion = Motion(np.zeros(3), np.array([12., 4., 2.]), 10.)
        self.mission = SimpleNamespace(duration=10., sample=lambda t: (*motion.sample(t), None))

    def test_sums_of_force_and_moment(self):
        acceleration = np.array([[1., 2., 0.], [-1., -.5, .3]])
        f = cable_forces(self.rho, self.static, 45., acceleration)
        w = f.reshape(2, -1) @ wrench_matrix(np.eye(3), self.rho).T
        np.testing.assert_allclose(w[:, :3], 45.*(acceleration+[0., 0., 9.81]), atol=1e-10)
        np.testing.assert_allclose(w[:, 3:], 0., atol=1e-10)
        with self.assertRaises(ValueError):
            cable_forces(self.rho, self.static, 45., [[0., 0., -10.]])

    def test_exact_hover_and_consistent_derivatives(self):
        plan = WrenchFormation(self.mission, self.payload, self.static, .05)
        for t in [0., 10.]:
            p, v, a, force = plan.sample(self.mission, t)
            np.testing.assert_allclose(p, self.hover+self.mission.sample(t)[0], atol=1e-10)
            np.testing.assert_allclose([v, a], 0., atol=1e-10)
            np.testing.assert_allclose(force, np.linalg.norm(self.static, axis=1))
        t, dt = 3.21, 1e-5
        p, v, a, force = plan.sample(self.mission, t)
        np.testing.assert_allclose(np.linalg.norm(p-self.rho.T-self.mission.sample(t)[0], axis=1), 5.)
        left = plan.sample(self.mission, t-dt)
        right = plan.sample(self.mission, t+dt)
        np.testing.assert_allclose(v, (right[0]-left[0])/(2.*dt), atol=1e-7)
        np.testing.assert_allclose(a, (right[1]-left[1])/(2.*dt), atol=1e-7)

    def test_preview_uses_only_route_and_matches_delayed_position_clock(self):
        plan = WrenchFormation(self.mission, self.payload, self.static, .05)
        now = 3.2
        masses = np.array([65., 65., 65.])
        current = plan.sample(self.mission, now)
        past = plan.sample(self.mission, now-.04)
        future = plan.sample(self.mission, now+.45)
        p, v, a, f = plan.command_sample(self.mission, now, masses, .04, True)
        np.testing.assert_allclose([p, v], past[:2])
        np.testing.assert_allclose(a[:, 2], current[2][:, 2])
        np.testing.assert_allclose(f, current[3])
        # Predicted net horizontal force includes each nominal cable load once.
        np.testing.assert_allclose(a[:, :2]*masses[:, None]+plan.spline(now)[:, :2],
                                   future[2][:, :2]*masses[:, None]+plan.spline(now+.45)[:, :2])
