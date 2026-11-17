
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
from control_candidates import CompositeIntegral

class CompositeTests(unittest.TestCase):
    def test_composite_input_and_freeze(self):
        c=CompositeIntegral(gain=1,c=1,limit=.8)
        np.testing.assert_allclose(c.command([.1,0,0],[.2,0,0],.1),[.03,0,0])
        np.testing.assert_allclose(c.command([10,0,0],[10,0,0],.1,enabled=False),[.03,0,0])
    def test_bound_reset_and_invalid_inputs(self):
        c=CompositeIntegral();c.command([100,0,0],[0,0,0],1)
        self.assertLessEqual(abs(c.value[0]),.8);c.reset()
        np.testing.assert_allclose(c.value,0)
        with self.assertRaises(ValueError):c.command([0,0,0],[0,0,0],0)
    def test_reduced_constant_bias_is_rejected(self):
        c=CompositeIntegral();p=0.;v=0.;dt=.002
        for k in range(15000):
            z=c.command([-p,0,0],[-v,0,0],dt)[0]
            a=-3.08*p-2.15*v+z-.4
            v+=dt*a;p+=dt*v
        self.assertLess(abs(p),.001)
