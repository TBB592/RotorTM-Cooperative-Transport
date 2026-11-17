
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
from nmpc_policy import hermite_reference,tracking_force


class TrackingTests(unittest.TestCase):
    def test_constant_velocity_reference_preserves_position_and_velocity(self):
        p0=np.array([0.,1.,2.]);v=np.array([.2,-.1,.3]);h=.2;p1=p0+h*v
        for s in [0.,.25,.5,1.]:
            p,vel=hermite_reference(p0,v,p1,v,h,s)
            np.testing.assert_allclose(p,p0+s*h*v,atol=1e-12)
            np.testing.assert_allclose(vel,v,atol=1e-12)

    def test_feedforward_is_preserved_and_feedback_opposes_deviation(self):
        nominal=np.array([0.,0.,10.]);zero=np.zeros(3)
        np.testing.assert_allclose(tracking_force(nominal,zero,zero,zero,zero,.6,np.eye(3)*7,np.eye(3)*2),nominal)
        force=tracking_force(nominal,zero,zero,np.array([.1,0,0]),np.array([.05,0,0]),.6,np.eye(3)*7,np.eye(3)*2)
        self.assertLess(force[0],0)
        self.assertEqual(force[2],10)
