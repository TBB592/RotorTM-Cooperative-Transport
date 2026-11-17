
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
from control_candidates import PreviewMPC, IntegralCorrection, historical_time_audit, DelayedStateFilter


class CandidateTests(unittest.TestCase):
    def test_mpc_hover_and_input_bounds(self):
        m = PreviewMPC()
        refs = np.zeros((m.N,6))
        np.testing.assert_allclose(m.command(np.zeros(6),refs),0,atol=1e-8)
        a=m.command(np.array([-100,0,0,0,0,0.]),refs)
        self.assertLessEqual(abs(a).max(),m.limit+1e-8)
        self.assertGreater(a[0],0)

    def test_integral_is_bounded_and_resettable(self):
        c=IntegralCorrection()
        for _ in range(1000):a=c.command(np.ones(3)*100,.01)
        self.assertLessEqual(abs(a).max(),c.limit+1e-8)
        c.reset()
        np.testing.assert_allclose(c.value,0)

    def test_time_audit_detects_speed_timestamp_mismatch(self):
        t=np.arange(0,10,.05)
        p=np.column_stack([t*.5,t*0,t*0]);v=np.column_stack([t*0+1,t*0,t*0])
        self.assertAlmostEqual(historical_time_audit(t,p,v)['位置导数与速度比例中位数'],.5,places=8)

    def test_delayed_estimator_predicts_constant_motion_causally(self):
        f=DelayedStateFilter(dt=.01,delay=.04)
        for k in range(100):
            x=np.zeros(13);x[0]=k*.01-.04;x[3]=1.;x[6]=1.
            y=f.update(x)
        self.assertAlmostEqual(y[0],.99,places=4)
        self.assertAlmostEqual(np.linalg.norm(y[6:10]),1.)
