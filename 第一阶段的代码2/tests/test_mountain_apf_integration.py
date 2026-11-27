import json
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import project_paths
from mountain_mission import height, make_mountain_mission, segment_hits_cylinder


class MountainAPFTests(unittest.TestCase):
    def setUp(self):
        filename = ROOT/'参数设置'/'运输任务'/'山地圆柱运输任务.json'
        self.config = json.loads(filename.read_text(encoding='utf-8-sig'))
        self.config.pop('随机圆柱布局', None)
        self.config['山脚绕障规划'] = 'APF'
        self.config['人工势场'] = {
            '步长_米': 2., '作用距离_米': 12., '样条参考点间距_米': 24.,
        }
        self.config.get('廊道扰动', {}).pop('参考穿越距离_米', None)

    def cylinder(self, x, y):
        bottom = float(height([x,y,0.], self.config['山地']))
        return [x,y,2.2,bottom,bottom+22.]

    def test_sparse_mountain_path_uses_apf_without_astar(self):
        columns = [self.cylinder(44.,9.), self.cylinder(90.,-9.), self.cylinder(135.,9.)]
        self.config['圆柱障碍_米'] = columns
        radius = self.config['编队保守球半径_米']
        self.assertTrue(all(segment_hits_cylinder([0.,0.,0.],[170.,0.,0.],c,radius)
                            for c in columns))
        with patch('mountain_mission.plan_3d', side_effect=AssertionError('APF cannot call A*')):
            mission, environment = make_mountain_mission(self.config)
        summary = mission.summary()
        self.assertEqual(summary['山脚绕障算法'], 'APF')
        segment = summary['人工势场分段记录'][0]
        self.assertGreater(segment['势场离散点数'], segment['样条参考点数'])
        self.assertGreater(segment['横向坐标范围_米'][1],9.)
        self.assertLess(segment['横向坐标范围_米'][0],-9.)
        self.assertEqual(summary['轨迹几何检查方法'],'样条采样加连续位移上界')
        self.assertEqual(len(environment.cylinders),3)
        self.assertTrue(np.isfinite(mission.duration))

    def test_center_line_obstacle_reports_apf_stall(self):
        self.config['圆柱障碍_米'] = [self.cylinder(44.,0.)]
        with patch('mountain_mission.plan_3d', side_effect=AssertionError('APF cannot call A*')):
            with self.assertRaisesRegex(ValueError, '人工势场.*局部停滞'):
                make_mountain_mission(self.config)


if __name__ == '__main__':
    unittest.main()
