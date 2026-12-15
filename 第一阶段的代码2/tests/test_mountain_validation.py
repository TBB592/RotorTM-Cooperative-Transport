"""Evidence checks for aggregate actuator limits and independent seed accounting."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import project_paths
from actuator_dynamics import AggregateActuators
from assess_mountain_validation import check_actuators, check_feedback, summarize


class ValidationTests(unittest.TestCase):
    def test_duplicate_seed_cannot_fill_a_missing_run(self):
        data = [{'种子': 7, '通过': True}, {'种子': 7, '通过': True}]
        with self.assertRaises(ValueError):
            summarize(data, [7, 8])
        data[1] = {'种子': 8, '通过': False}
        self.assertEqual(summarize(data, [7, 8])['通过比例'], .5)

    def test_full_success_does_not_imply_certain_success(self):
        rows = [{'种子': n, '通过': True} for n in range(30)]
        low, high = summarize(rows, range(30))['二项精确95%区间']
        self.assertAlmostEqual(low, .025**(1/30))
        self.assertEqual(high, 1.)

    def test_rate_limited_with_and_without_hard_clip(self):
        model = AggregateActuators([100.]*3, np.ones((3, 3))*10, tau=.05,
                                   force_rate=30., moment_rate=20.)
        cfg = {'时间常数_秒': .05, '推力变化率_牛每秒': 30., '力矩变化率_牛米每秒': 20.}
        for i, f in enumerate([90., 120.]):
            model.step(np.full(3, f), np.full((3, 3), 5.), .01, i*.01)
        table = np.array(model.rows)
        stats = check_actuators(table, cfg, 100., np.full(9, 10.), .01)
        self.assertEqual(stats, {'推力硬裁剪周期': 1, '力矩硬裁剪周期': 0,
                                 '推力速率受限周期': 2, '力矩速率受限周期': 2})
        table[-1, 7] += .05
        with self.assertRaisesRegex(ValueError, '推力执行动态'):
            check_actuators(table, cfg, 100., np.full(9, 10.), .01)

    def test_current_position_cannot_pass_as_delayed_feedback(self):
        cfg = {'随机种子': 9, '控制步_秒': .01, '位置姿态反馈模型': {
            '通信时延_秒': .04, '每轴姿态旋转向量标准差_度': 0.,
            '每轴机体角速度标准差_弧度每秒': 0., '每轴世界位置标准差_米': 0.,
            '每轴世界速度标准差_米每秒': 0.}}
        h = np.zeros((6, 14))
        h[:, 0] = h[:, 2] = np.arange(6)*.01
        f = np.zeros((2, 168))
        f[1, [0, 2, 8, 60]] = .05
        f[1, [3, 112]] = .01
        check_feedback(f, h, cfg)
        f[1, 112] = .05
        with self.assertRaisesRegex(ValueError, '实际送达位置'):
            check_feedback(f, h, cfg)

    def test_replay_geometry_exposes_inconsistent_spacing_and_cable_lengths(self):
        from xml.etree import ElementTree as ET
        from assess_mountain_validation import check_geometry
        world = ET.fromstring("""<mujoco><worldbody><body name="payload"><site pos="1 0 0"/>
            <site pos="0 1 0"/><site pos="-1 0 0"/></body></worldbody></mujoco>""")
        q = np.zeros((2, 4, 7))
        q[:, :, 3] = 1.
        q[:, 1:, :3] = [[1., 0., 5.], [0., 1., 5.], [-1., 0., 5.]]
        h = np.zeros((2, 32))
        h[:, 31] = np.sqrt(2.)
        h[:, 21:24] = 5.
        check_geometry(h, q, world)
        h[1, 31] += .01
        with self.assertRaisesRegex(ValueError, '机间距'):
            check_geometry(h, q, world)
        h[1, 31] = h[0, 31]
        h[0, 21] -= .01
        with self.assertRaisesRegex(ValueError, '绳端点'):
            check_geometry(h, q, world)

    def test_wind_replay_rejects_unrecorded_load(self):
        from assess_mountain_validation import check_wind
        from corridor_environment import CorridorEnvironment
        cfg = {'障碍包围盒_米': [], '廊道扰动': {'区域_米': [[1.,-2.,-2.],[4.,2.,2.]],
                                           '外力世界系_牛': [0.,2.,0.]}}
        env = CorridorEnvironment(cfg)
        h = np.zeros((5, 39))
        h[:, 2] = np.arange(5)
        times = np.arange(5)*.01
        for i, t in enumerate(times):
            h[i, 36:39] = env.wrench(h[i, 2:5], t)[0]
        summary = {'风区非零外力轨迹长度估计_米': 1., '峰值风力_牛': h[:, 37].max()}
        check_wind(h, cfg, times, summary)
        h[0, 37] = 1.
        with self.assertRaisesRegex(ValueError, '风载'):
            check_wind(h, cfg, times, summary)
