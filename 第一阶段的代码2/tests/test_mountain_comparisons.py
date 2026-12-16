import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import project_paths
from assess_mountain_comparisons import METRICS, check_load_cell, compare
from assess_mountain_validation import check_feedback
from mountain_feedback import MountainFeedback
from run_mountain_comparisons import CONTROL, CANDIDATE, design


class ComparisonTests(unittest.TestCase):
    def test_validation_groups_are_disjoint(self):
        holdout = design('holdout')
        stress = design('stress')
        self.assertEqual(len(set(holdout)), 60)
        self.assertEqual(len(set(stress)), 42)
        self.assertFalse(set(s for s, _, _ in holdout) & set(s for s, _, _ in stress))

    def test_failures_remain_in_denominator_but_not_in_paired_tracking(self):
        rows = []
        for seed in range(3):
            for arm in (CONTROL, CANDIDATE):
                passed = not (seed == 1 and arm == CONTROL)
                result = {'控制器': arm, '种子': seed, '通过': passed}
                if passed:
                    result.update({k: float(seed)+(arm == CONTROL) for k in METRICS})
                rows.append(result)
        summary = compare(rows, range(3))
        self.assertEqual(summary[CONTROL]['通过数'], 2)
        self.assertEqual(summary[CONTROL]['运行数'], 3)
        self.assertEqual(summary['双方均通过的种子'], [0, 2])
        self.assertEqual(summary['配对差值'][METRICS[0]]['每对差值'], [-1., -1.])
        with self.assertRaises(ValueError):
            compare(rows+[rows[0]], range(3))

    def test_reconstruct_imu_noise_from_independent_seed(self):
        sensor = MountainFeedback('local_imu_delay', seed=4, delay=.06, attitude_std_deg=.1,
                                  angular_rate_std=.01, separate_imu=True)
        cfg = {'随机种子': 4, '控制步_秒': .01, '位置姿态反馈模型': sensor.configuration()}
        h = np.zeros((21, 14))
        h[:, 0] = h[:, 2] = np.arange(len(h))*.01
        rows = []
        for step, point in enumerate(h):
            state = np.zeros((4, 13))
            state[:, 6] = 1.
            state[0, 0] = point[2]
            x = sensor.sample(step, state)
            if step % 5 == 0:
                rows.append(np.r_[point[0], 2, x.time, x.source_time, x.imu_time, state.ravel(),
                                  x.measured.ravel(), x.feedback.ravel(), np.zeros(4)])
        table = np.array(rows)
        check_feedback(table, h, cfg)
        table[2, 70] += .002
        with self.assertRaisesRegex(ValueError, '角速度噪声'):
            check_feedback(table, h, cfg)

    def test_tension_filter_and_sensor_stream_are_distinct(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            raw = np.zeros((20, 21))
            raw[:, 0] = np.arange(20)*.01
            raw[:, 18:21] = [0., 100., 200.]
            np.savetxt(folder/'山地连续接触原始记录.csv', raw, delimiter=',', header='raw')
            sensed = np.maximum(0., raw[:, 18:21]*1.03+np.random.default_rng([5,2]).normal(0., .5, (20, 3)))
            filtered = np.zeros_like(sensed)
            for i in range(len(filtered)):
                filtered[i] = filtered[i-1] + (-np.expm1(-.01/.12))*(sensed[i]-filtered[i-1])
            table = np.column_stack((raw[:, 0], raw[:, 18:21], sensed, filtered))
            np.savetxt(folder/'绳力测量.csv', table, delimiter=',', header='load')
            check_load_cell(folder, 5, .01)
            table[-1, -1] += 1.
            np.savetxt(folder/'绳力测量.csv', table, delimiter=',', header='load')
            with self.assertRaisesRegex(ValueError, '绳力滤波'):
                check_load_cell(folder, 5, .01)

    def test_septic_rechecks_are_separate_from_new_combined_seeds(self):
        from run_mountain_comparisons import shutdown_for
        from run_shutdown_pairs import SEEDS
        self.assertEqual(shutdown_for('holdout'), 'linear')
        self.assertEqual(shutdown_for('stress'), 'linear')
        self.assertEqual(shutdown_for('recheck'), 'septic')
        self.assertEqual(shutdown_for('combined'), 'septic')
        self.assertEqual(design('recheck'), [t for t in design('stress') if t[1] in ('slow', 'combined')])
        self.assertEqual(len(design('recheck')), 12)
        self.assertEqual(design('combined'), [(n, 'combined', CANDIDATE) for n in range(6600, 6630)])
        earlier = set(SEEDS) | {s for b in ('stress', 'holdout') for s, _, _ in design(b)}
        self.assertTrue(earlier.isdisjoint(s for s, _, _ in design('combined')))

    def test_combined_statistics_keep_failures_in_the_denominator(self):
        from assess_mountain_comparisons import combined_stats
        failed = {'种子': 3, '通过': False}
        passed = {'种子': 4, '通过': True, '结束_秒': 200., '受风期间位置RMSE_米': .2,
                  '末秒实际推力峰值_牛': .0001, '起吊最大单绳张力_牛': 2500.,
                  **{k: 3. for k in METRICS}}
        summary = combined_stats([failed, passed], [3, 4])
        self.assertEqual(summary['通过比例'], .5)
        self.assertEqual(summary['通过样本统计']['末秒实际推力峰值_牛']['均值'], .0001)
        self.assertNotIn('通过样本统计', combined_stats([failed], [3]))

    def test_recheck_allows_new_filename_metadata_but_rejects_a_different_plant(self):
        import json
        from assess_mountain_comparisons import recheck_original
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            old, new = root/'old', root/'new'
            data = np.zeros((12, 36))
            data[:, 0] = np.arange(12)*.01
            data[6:, 1] = 5.
            for path in (old, new):
                path.mkdir()
                (path/'模型.xml').write_text('<mujoco/>', encoding='utf-8')
                np.savetxt(path/'山地连续接触原始记录.csv', data, delimiter=',', header='trial')
            verdict = {'通过': False, '异常': None}
            (old/'结果摘要.json').write_text(json.dumps(verdict), encoding='utf-8')
            (root/'test.json').write_text(json.dumps({'目录': str(old), **verdict}), encoding='utf-8')
            cfg = {'源码SHA256': 'old', '模块SHA256': {'large_mountain_ground_cycle.py': 'old', 'plant.py': 'a'},
                   '物理步_秒': .002}
            (old/'输入参数.json').write_text(json.dumps(cfg), encoding='utf-8')
            cfg.update(停机减推曲线='septic', 停机减推时间_秒=1.5, 起吊轨迹='direct', 起吊参考时长_秒=24.)
            cfg['模块SHA256']['large_mountain_ground_cycle.py'] = 'new'
            cfg['源码SHA256'] = 'new'
            row = {'通过': True}
            recheck_original(root, 'test', new, cfg, row)
            self.assertEqual(row['减推前一致周期数'], 6)
            self.assertFalse(row['线性通过'])
            cfg['模块SHA256']['plant.py'] = 'b'
            with self.assertRaisesRegex(ValueError, '输入不一致'):
                recheck_original(root, 'test', new, cfg, row)

    def test_followup_staged_seeds_and_control_settings_are_frozen(self):
        from run_mountain_comparisons import DESIGNS, pickup_for, shutdown_for
        from run_mountain_pickup_pairs import HOLDOUT
        self.assertEqual(design('staged'), [(n, 'combined', CANDIDATE) for n in range(6800, 6830)])
        self.assertTrue(set(HOLDOUT).isdisjoint(DESIGNS['staged'][0]))
        self.assertEqual(shutdown_for('staged'), 'septic')
        for batch in DESIGNS:
            self.assertEqual(pickup_for(batch), 'staged' if batch == 'staged' else 'direct')
