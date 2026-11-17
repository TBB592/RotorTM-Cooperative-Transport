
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
from upstream_analysis import quaternion_rpy, record_health

class AnalysisTests(unittest.TestCase):
    def test_rotation_and_invalid_quaternion(self):
        np.testing.assert_allclose(quaternion_rpy([[1,0,0,0],[2**-.5,0,0,2**-.5]]),[[0,0,0],[0,0,90]],atol=1e-7)
        with self.assertRaises(ValueError):quaternion_rpy([[0,0,0,0]])

    def test_stale_repeated_payload_cannot_pass(self):
        health=record_health([0,1,1,1],{'无人机1消息年龄_秒':np.array([0,0,.3,1])})
        self.assertFalse(health['时间严格前进'])
        self.assertGreater(health['最大消息年龄绝对值_秒'],.9)
        self.assertFalse(health['记录完整性通过'])

    def test_normal_record(self):
        self.assertTrue(record_health([0,.05,.1],{'无人机1消息年龄_秒':np.array([0,.001,.002])})['记录完整性通过'])

    def test_advancing_clock_does_not_validate_frozen_state(self):
        t=np.arange(0,3,.05)
        c={'无人机1消息年龄_秒':t*0}
        for a in 'XYZ':c['载荷实际%s_米'%a]=t*0;c['载荷参考%s_米'%a]=t if a=='X' else t*0
        self.assertFalse(record_health(t,c)['记录完整性通过'])

if __name__=='__main__':unittest.main()
