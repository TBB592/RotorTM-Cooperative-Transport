import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import project_paths
from replay_mountain_lift import summarize_lift


class LiftReplayTests(unittest.TestCase):
    def test_each_tendon_has_its_own_engagement_and_peak(self):
        data = np.zeros((6, 10))
        data[:, 0] = np.arange(6)*.002
        data[1, 2:4] = [1500., 1600.]
        data[1, 8:10] = [.91, .89]
        data[3, 1] = 900.
        data[3, 7] = .78
        data[4, 1] = 1800.
        data[5, 1:4] = 1000.
        result = summarize_lift(data, .002)
        self.assertEqual(result['三绳首次承力时刻_秒'], [.006, .002, .002])
        self.assertEqual(result['首次承力时端距变化率_米每秒'], [.78, .91, .89])
        self.assertEqual(result['三绳峰值时刻_秒'], [.008, .002, .002])
        self.assertEqual(result['任一绳超过1000牛的累计时间_秒'], .004)
        self.assertEqual(result['最大单绳张力_牛'], 1800.)
        with self.assertRaisesRegex(ValueError, '时钟'):
            summarize_lift(data[::2], .002)
        data[:, 3] = 0.
        with self.assertRaisesRegex(ValueError, '未承载'):
            summarize_lift(data, .002)
