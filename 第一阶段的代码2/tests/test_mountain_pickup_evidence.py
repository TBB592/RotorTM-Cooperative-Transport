"""Reproduce both sides of the archived 6707 failure without private raw runs."""
import json
import sys
import unittest
from importlib.util import find_spec
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import project_paths
from assess_mountain_validation import ROOT, check_feedback, records
from assess_mountain_comparisons import check_load_cell
from inspect_mountain_pickup import decompose
from replay_mountain_lift import replay_lift

PAIR = ROOT/'报告/山地队形配对_20261215/起吊分段/推力裁剪_6707'


class EvidenceTests(unittest.TestCase):
    def test_delivered_packets_and_100hz_thrust_limit(self):
        for profile, expected, peak, csv in (
                ('direct', 1, 932.617786, '原连续起吊推力分量.csv'),
                ('staged', 0, 863.375415, '分段起吊推力分量.csv')):
            folder = PAIR/profile
            cfg = json.loads((folder/'输入参数.json').read_text(encoding='utf-8'))
            h = records(folder, '山地连续接触原始记录.csv')
            check_feedback(records(folder, '飞控反馈采样.csv'), h, cfg)
            check_load_cell(folder, 6707, .01)
            data = decompose(folder)
            np.testing.assert_allclose(data, records(PAIR, csv), atol=1e-7, rtol=0)
            a = records(folder, '执行器请求与实际.csv')
            self.assertAlmostEqual(a[:, 1:4].max(), peak, places=5)
            clips = np.argwhere(a[:, 1:4] > 931.95)
            self.assertEqual(len(clips), expected)
            if expected:
                self.assertEqual(clips.tolist(), [[1185, 0]])
                np.testing.assert_allclose(a[1185, [0, 4, 7]], [11.85, 931.95, 850.261291])

    @unittest.skipUnless(find_spec('mujoco'), '需要 MuJoCo')
    def test_both_prefixes_reintegrate(self):
        import mujoco
        for profile, peak in [('direct', 3443.11331), ('staged', 693.66557)]:
            folder = PAIR/profile
            cfg = json.loads((folder/'输入参数.json').read_text(encoding='utf-8'))
            if cfg['物理引擎'] != 'MuJoCo '+mujoco.__version__:
                self.skipTest('需要同版求解器')
            metrics, _ = replay_lift(folder)
            self.assertEqual(metrics['回放核对帧数'], 2518)
            self.assertAlmostEqual(metrics['最大单绳张力_牛'], peak, places=4)
