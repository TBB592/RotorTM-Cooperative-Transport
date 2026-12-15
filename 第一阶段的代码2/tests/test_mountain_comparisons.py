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
