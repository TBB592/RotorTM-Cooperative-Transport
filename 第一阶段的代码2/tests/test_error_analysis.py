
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
from error_analysis import error_metrics,quaternion_angle,paired_summary

class ErrorTests(unittest.TestCase):
    def test_constant_bias_has_no_dynamic_variation(self):
        r=error_metrics([0,1,2],np.tile([.1,-.2,0],(3,1)))
        self.assertAlmostEqual(r['时间加权RMSE_米'],np.sqrt(.05))
        self.assertAlmostEqual(r['去均值波动RMS_米'],0.)
    def test_irregular_sampling_uses_time_not_row_count(self):
        r=error_metrics([0,1,3],[[0,0,0],[1,0,0],[3,0,0]])
        self.assertAlmostEqual(r['时间加权RMSE_米'],np.sqrt(3.5))
        self.assertAlmostEqual(r['平均偏差XYZ_米'][0],1.5)
    def test_quaternion_sign_invariance_and_large_angle(self):
        self.assertAlmostEqual(float(quaternion_angle([[1,0,0,0]],[[-1,0,0,0]])[0]),0)
        self.assertAlmostEqual(float(quaternion_angle([[1,0,0,0]],[[0,1,0,0]])[0]),180)
        with self.assertRaises(ValueError):quaternion_angle([[0,0,0,0]],[[1,0,0,0]])
    def test_duplicate_time_is_rejected(self):
        with self.assertRaises(ValueError):error_metrics([0,0],np.zeros((2,3)))
    def test_pairing_is_at_run_level(self):
        r=paired_summary([1,2,3],[.5,1.5,2.5])
        self.assertEqual(r['配对次数'],3)
        self.assertAlmostEqual(r['候选减基线均值'],-.5)
        with self.assertRaises(ValueError):paired_summary([1,2],[1])
