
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
from constrained_allocation import CableAllocator,wrench_matrix

class AllocationTests(unittest.TestCase):
    def setUp(self):
        self.rho=np.array([[.3,-.15,-.15],[0,.26,-.26],[0,0,0]])
        self.A=wrench_matrix(np.eye(3),self.rho)
    def test_inactive_constraints_reproduce_pseudoinverse(self):
        w=np.array([.1,.05,13.734,0,0,0])
        r=CableAllocator().solve(self.A,w,np.tile([0,0,5.886],(3,1)),[12.4875]*3)
        np.testing.assert_allclose(r['mu'].ravel(),np.linalg.pinv(self.A)@w,atol=1e-10)
        self.assertEqual(r['code'],0)
    def test_infeasible_request_retains_residual_and_bounds(self):
        r=CableAllocator().solve(self.A,[0,0,100,0,0,0],np.zeros((3,3)),[3]*3)
        self.assertEqual(r['code'],2)
        self.assertGreater(np.linalg.norm(r['residual'][:3]),80)
        self.assertLessEqual(r['violation'],1e-6)
        self.assertTrue(np.all(r['mu'][:,2]>=.05-1e-7))
    def test_active_constraints_redistribute_without_wrench_error(self):
        r=CableAllocator().solve(self.A,[3,0,13,0,0,0],np.tile([0,0,5.886],(3,1)),[11,13,13])
        self.assertEqual(r['code'],1)
        self.assertLess(np.linalg.norm(r['residual']),1e-6)
        self.assertLess(r['mu'][0,0],r['mu'][1,0])
        self.assertLessEqual(r['violation'],1e-6)
    def test_rejects_impossible_bias_budget(self):
        with self.assertRaises(ValueError):CableAllocator().solve(self.A,[0,0,10,0,0,0],np.tile([0,0,20],(3,1)),[1]*3)
    def test_invalid_values_rejected(self):
        with self.assertRaises(ValueError):CableAllocator().solve(self.A,[0,0,float('nan'),0,0,0],np.zeros((3,3)),[10]*3)
