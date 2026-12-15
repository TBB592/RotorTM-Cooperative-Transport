"""Evidence checks for aggregate actuator limits and independent seed accounting."""
import json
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

    def test_rotated_pad_footprint_uses_pre_transition_phase(self):
        from xml.etree import ElementTree as ET
        from assess_mountain_validation import check_pad_projection
        world = ET.fromstring('<mujoco><worldbody>'+
                              '<body><geom size="2 1 .5"/></body>'*4+
                              '<geom name="launch_pad" pos="0 0 0" size="7 7 .1"/>'
                              '<geom name="summit_pad" pos="20 0 0" size="9 8 .1"/>'
                              '</worldbody></mujoco>')
        q = np.zeros((2, 4, 7))
        q[:, :, 3] = 1.
        q[0, :, 0] = 3.
        q[1, :, 0] = 23.
        q[1, :, [3, 6]] = np.sqrt(.5)  # quarter turn about Z
        h = np.zeros((2, 46))
        h[:, 1] = [2, 4]
        h[:, 14:18] = 100.
        h[0, 42:46] = 2.
        h[1, 42:46] = 5.
        h[0, 14] = 0.
        margin = check_pad_projection(h, q, world, np.array([1, 4]), np.full(4, 100.))
        np.testing.assert_allclose(margin, [5., 2., 2., 2.])
        with self.assertRaisesRegex(ValueError, '平台投影'):
            check_pad_projection(h, q, world, h[:, 1], np.full(4, 100.))

    def test_terminal_metrics_include_first_sample_but_exclude_earlier_peaks(self):
        from assess_mountain_validation import terminal_metrics
        h = np.zeros((3, 36))
        h[:, 0] = [2.99, 3., 4.]
        h[0, 18:36] = 20.
        h[1, 26] = .002
        h[2, 19] = .0002
        h[1, 34] = .04
        self.assertEqual(terminal_metrics(h), {'末秒实际推力峰值_牛': .002,
                                            '末秒绳力峰值_牛': .0002,
                                            '末秒速度峰值_米每秒': .04})

    def test_recorded_shutdown_force_can_be_rebuilt_at_two_lags(self):
        path = Path(__file__).resolve().parents[2]/'报告/山地队形配对_20261215/停机复验/开发种子'
        for arm, expected in [('线性减推', [.0004200436, .0028053669]),
                              ('七次平滑减推', [.0000086534, .0000916777])]:
            cfg = json.loads((path/(arm+'_输入参数.json')).read_text(encoding='utf-8-sig'))
            table = np.loadtxt(path/(arm+'_执行器请求与实际.csv'), delimiter=',', skiprows=1)
            dt = cfg['控制步_秒']
            step = cfg['非理想参数来源']['执行器']['推力变化率_牛每秒']*dt
            upper = cfg['参数快照']['能力接口']['每机最大总推力_牛']
            tail = table[:, 0] >= table[-1, 0]-1.
            zero = round(1.5/dt)
            self.assertTrue(np.all(table[zero:, 1:4] == 0.))
            for tau, peak in zip((.05, .06), expected):
                # Hold the recorded input fixed. This is an isolated actuator
                # replay, never another closed-loop flight.
                force = np.empty_like(table[:, 7:10])
                force[0] = table[0, 7:10]
                gain = -np.expm1(-dt/tau)
                for i, request in enumerate(table[1:, 1:4], 1):
                    delta = (np.clip(request, 0., upper)-force[i-1])*gain
                    force[i] = force[i-1]+np.clip(delta, -step, step)
                if tau == .06:
                    np.testing.assert_allclose(force, table[:, 7:10], rtol=0., atol=1e-10)
                self.assertAlmostEqual(force[tail].max(), peak, places=9)
                self.assertAlmostEqual(force[tail].max(), force[zero].max()*np.exp(-.51/tau))
                self.assertEqual(force[-101:].max() < .001, peak < .001)
