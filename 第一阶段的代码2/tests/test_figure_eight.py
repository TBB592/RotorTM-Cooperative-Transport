
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import unittest
import numpy as np
from figure_eight import FigureEightMission, StartGate


class FigureEightTests(unittest.TestCase):
    def test_rest_start_rest_return_and_real_eight(self):
        m = FigureEightMission(laps=2)
        for t in [0, m.duration]:
            p, v, a, j = m.sample(t)
            np.testing.assert_allclose(p, 0, atol=1e-10)
            np.testing.assert_allclose(v, 0, atol=1e-10)
            np.testing.assert_allclose(a, 0, atol=1e-10)
        positions = np.array([m.sample(t)[0] for t in np.linspace(0, m.motion_duration, 2001)])
        self.assertGreater(positions[:, 0].max(), 2.4)
        self.assertLess(positions[:, 0].min(), -2.4)
        self.assertGreater(positions[:, 1].max(), 1.9)
        self.assertLess(positions[:, 1].min(), -1.9)

    def test_derivatives_limits_and_consistency(self):
        m = FigureEightMission(speed=1, acceleration=.5, jerk=.25)
        for t in np.linspace(0, m.motion_duration, 1001):
            p, v, a, j = m.sample(t)
            self.assertLessEqual(np.linalg.norm(v), 1+1e-10)
            self.assertLessEqual(np.linalg.norm(a), .5+1e-10)
            self.assertLessEqual(np.linalg.norm(j), .25+1e-10)
        t = m.motion_duration*.37
        h = 1e-4
        for k in range(3):
            numerical = (m.sample(t+h)[k]-m.sample(t-h)[k])/(2*h)
            np.testing.assert_allclose(numerical, m.sample(t)[k+1], atol=1e-7)

    def test_start_gate_never_starts_automatically(self):
        g = StartGate()
        self.assertFalse(g.event.is_set())
        self.assertTrue(g.request()[0])
        self.assertTrue(g.event.is_set())
        self.assertFalse(g.request()[0])
        g.finish()
        self.assertFalse(g.request()[0])

    def test_invalid(self):
        for kw in [{'laps':0}, {'laps':1.5}, {'speed':0}, {'jerk':float('nan')}]:
            with self.assertRaises(ValueError): FigureEightMission(**kw)
