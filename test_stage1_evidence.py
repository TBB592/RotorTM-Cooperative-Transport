import sys
import tempfile
import unittest
from pathlib import Path

BASE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE / 'RotorTM-Python-ROS/rotor_tm_utils/src'))


class EvidenceTests(unittest.TestCase):
    def test_snapshot_retains_original_file_content(self):
        from rotor_tm_utils.experiment_evidence import freeze_files, save_evidence
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config = root / '载荷.yaml'
            config.write_text('mass: 0.278\n', encoding='utf-8')
            original = config.read_bytes()
            frozen = freeze_files([config])
            config.write_text('mass: 99\n', encoding='utf-8')
            out = root / '结果'
            save_evidence(out, {'schema': 1, 'files': frozen}, {'开关': True})
            self.assertEqual(frozen[0]['原始内容'].encode('utf-8'), original)
            self.assertEqual(next((out / '参数文件快照').glob('*')).read_bytes(), original)

    def test_missing_runtime_snapshot_not_claimed_complete(self):
        from rotor_tm_utils.experiment_evidence import save_evidence
        with tempfile.TemporaryDirectory() as directory:
            result = save_evidence(Path(directory), {}, {})
            self.assertFalse(result['启动证据完整'])


class ProcessTests(unittest.TestCase):
    def test_midflight_violation_cannot_be_hidden_by_final_success(self):
        from stage1_process_evaluation import evaluate_rows
        rows = []
        for t, x in [(0, 0), (1, .2), (2, 0), (3, 0), (4, 0), (5, 0), (6, 0), (7, 0)]:
            rows.append({'任务时间_秒': t, '载荷实际X_米': x, '载荷实际Y_米': 0,
                         '载荷实际Z_米': 1, '载荷参考X_米': 0, '载荷参考Y_米': 0,
                         '载荷参考Z_米': 1, '载荷倾角_度': 0})
        result = evaluate_rows(rows)
        self.assertFalse(result['位置误差全程通过'])
        self.assertGreater(result['位置超限持续时间_秒'], 0)
        self.assertIsNone(result['推力边界通过'])
        self.assertIsNone(result['末段速度通过'])
        duplicate = [dict(rows[0])] + rows
        result = evaluate_rows(duplicate)
        self.assertEqual(result['重复任务时间行数'], 1)


if __name__ == '__main__':
    unittest.main()
