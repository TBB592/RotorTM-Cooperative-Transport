import csv
import tempfile
import unittest
from pathlib import Path


class PlotDataTests(unittest.TestCase):
    def test_metrics_follow_recorded_values(self):
        from experiment_plots import read_plot_data
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / '中文采样数据.csv'
            fields = ['任务时间_秒'] + ['载荷实际%s_米' % a for a in 'XYZ'] + ['载荷参考%s_米' % a for a in 'XYZ'] + ['载荷倾角_度']
            with path.open('w', encoding='utf-8-sig', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(fields)
                writer.writerow([0, 3, 4, 0, 0, 0, 0, 2])
                writer.writerow([2, 0, 0, 0, 0, 0, 0, 1])
            data = read_plot_data(path)
            self.assertEqual(data['error'].tolist(), [5, 0])
            self.assertEqual(data['time'].tolist(), [0, 2])

    def test_empty_and_missing_columns_are_rejected(self):
        from experiment_plots import read_plot_data
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / '中文采样数据.csv'
            for content in ['', '任务时间_秒\n0\n']:
                path.write_text(content, encoding='utf-8-sig')
                with self.assertRaises(ValueError):
                    read_plot_data(path)

    def test_all_images_and_source_preservation(self):
        from experiment_plots import generate_plots, read_plot_data, save_plots_safely
        with tempfile.TemporaryDirectory(prefix='plot_test_') as directory:
            path = Path(directory) / '中文采样数据.csv'
            fields = ['任务时间_秒', '载荷倾角_度']
            fields += ['载荷%s%s_米' % (kind, axis) for kind in ['实际', '参考'] for axis in 'XYZ']
            for i in range(1, 4):
                fields += ['绳索%d%s端拉力_牛' % (i, end) for end in ['载荷', '无人机']]
                fields += ['绳索%d最大应变_无量纲' % i, '绳索%d松弛段数量' % i]
                fields += ['无人机%d速度%s_米每秒' % (i, axis) for axis in 'XYZ']
            with path.open('w', encoding='utf-8-sig', newline='') as f:
                writer = csv.DictWriter(f, fields)
                writer.writeheader()
                for time in [0, 1, 2]:
                    row = dict.fromkeys(fields, 0)
                    row['任务时间_秒'] = time
                    writer.writerow(row)
            original = path.read_bytes()
            images = generate_plots(directory)
            self.assertEqual(len(images), 6)
            self.assertTrue(all((Path(directory) / p).stat().st_size > 10000 for p in images))
            self.assertEqual(path.read_bytes(), original)
            # Invalid inputs must produce an explicit failure, not invented zero data.
            path.write_text(path.read_text(encoding='utf-8-sig').replace('0,0,', '0,nan,', 1), encoding='utf-8-sig')
            with self.assertRaises(ValueError):
                read_plot_data(path)
            self.assertEqual(save_plots_safely(directory), [])
            self.assertTrue((Path(directory) / '图片生成失败.txt').exists())


if __name__ == '__main__':
    unittest.main()
