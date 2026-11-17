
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
from route_planning import plan_route, segment_clear, WaypointMission


class RouteTests(unittest.TestCase):
    def test_obstacle_detour_and_continuous_segment_clearance(self):
        obstacles=[(4.,3.,1.)]
        path=plan_route((0,0),(8,6),obstacles,envelope=.9)
        self.assertGreater(len(path),2)
        for a,b in zip(path[:-1],path[1:]):self.assertTrue(segment_clear(a,b,obstacles,.9))
        np.testing.assert_allclose(path[0],[0,0]);np.testing.assert_allclose(path[-1],[8,6])

    def test_waypoints_stop_without_cutting_obstacle_corners(self):
        path=plan_route((0,0),(8,6),[(4,3,1)],envelope=.9)
        m=WaypointMission(path)
        for t in np.cumsum(m.times):
            p,v,a,j=m.sample(t)
            np.testing.assert_allclose(v,0,atol=1e-9)
            np.testing.assert_allclose(a,0,atol=1e-9)
        for t in np.linspace(0,m.duration,1001):
            p,v,a,j=m.sample(t)
            self.assertTrue(segment_clear(p[:2],p[:2],[(4,3,1)],.9))

    def test_blocked_start_rejected(self):
        with self.assertRaises(ValueError):plan_route((4,3),(8,6),[(4,3,1)],envelope=.9)
