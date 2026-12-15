import json
from importlib.util import find_spec
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import project_paths
from replay_mountain_lift import replay_lift, summarize_lift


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

    @unittest.skipUnless(find_spec('mujoco'), '重积分需要 MuJoCo')
    def test_versioned_joint_sample_reconstructs_pose_and_tension(self):
        import mujoco
        folder = Path(__file__).resolve().parents[2]/'报告/山地队形配对_20261215/联合验证/种子6600'
        expected = json.loads((folder/'起吊子步摘要.json').read_text(encoding='utf-8'))
        if 'MuJoCo '+mujoco.__version__ != expected['物理引擎']:
            self.skipTest('跨版本求解器不要求逐帧重积分相同')
        stats, steps = replay_lift(folder)
        self.assertEqual(stats['种子'], 6600)
        self.assertEqual(len(steps), 12550)
        self.assertLessEqual(stats['回放qpos最大分量差'], 1e-8)
        self.assertLessEqual(stats['控制步张力最大差_牛'], 1e-6)
        np.testing.assert_allclose(stats['三绳峰值_牛'], expected['三绳峰值_牛'], rtol=1e-7)
        self.assertAlmostEqual(stats['任一绳超过1000牛的累计时间_秒'], .016)
