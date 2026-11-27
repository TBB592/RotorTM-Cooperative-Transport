import json
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import project_paths  # activates project module paths
from known_obstacle_mission import make_known_obstacle_mission
from mountain_mission import segment_hits_cylinder


def payload(length=1., vehicle=.25):
    return SimpleNamespace(
        nquad=1,
        cable_length=np.array([length]),
        rho_vec_list=np.zeros((3,1)),
        vehicle_geometry={
            '无人机保守球半径_米': vehicle,
            '箱体尺寸_米': [.3,.4,.5],
            '几何中心相对质心_米': [.1,0.,0.],
        },
    )


def config():
    return {
        '障碍_中心XY及半径_米': [[4.,0.,1.]],
        '圆柱Z区间_米': [-1.5,1.5],
        '假设系统水平包络_米': 1.,
        '栅格分辨率_米': .25,
        '路线': {'路径点_米': [[0.,0.,0.],[8.,0.,0.]],
               '参考速度加速度jerk上限': [1.,.5,.25]},
    }


class KnownObstacleMissionTests(unittest.TestCase):
    def test_replans_stored_line_using_physically_derived_clearance(self):
        mission, env = make_known_obstacle_mission(config(), payload())
        self.assertGreater(len(mission.path), 2)
        self.assertEqual(env.cylinders, [(4.,0.,1.,-1.5,1.5)])
        radius = mission.summary()['有效规划包络_米']
        self.assertEqual(radius, 1.25)
        for a,b in zip(mission.path,mission.path[1:]):
            self.assertFalse(segment_hits_cylinder(a,b,env.cylinders[0],radius))

    def test_runtime_checks_actual_components_and_cylinder_heights(self):
        _, env = make_known_obstacle_mission(config(), payload())
        state = np.zeros(26)
        state[[6,19]] = 1.
        state[:3], state[13:16] = [4.,0.,-2.], [4.,0.,2.]
        hits = env.collision(state,payload(),.25,.35)
        self.assertIn('绳索1/圆柱障碍0',hits)
        self.assertNotIn('箱体/圆柱障碍0',hits)
        self.assertNotIn('无人机1/圆柱障碍0',hits)
        state[[2,15]] = [2.,2.5]
        self.assertEqual(env.collision(state,payload(),.25,.35),[])
        state[[2,15]] = [0.,.5]
        hits = env.collision(state,payload(),.25,.35)
        self.assertIn('箱体/圆柱障碍0',hits)
        self.assertIn('无人机1/圆柱障碍0',hits)

    def test_old_small_map_rejects_current_heavy_scale(self):
        data = json.loads((ROOT/'参数设置/运输任务/已知障碍规划任务.json').read_text(encoding='utf-8'))
        with self.assertRaisesRegex(ValueError,'已知障碍旧地图与真实机型几何不兼容'):
            make_known_obstacle_mission(data,payload(length=5.,vehicle=2.14))

    def test_missing_true_box_size_is_rejected(self):
        parameters=payload()
        del parameters.vehicle_geometry['箱体尺寸_米']
        with self.assertRaisesRegex(ValueError,'箱体尺寸_米'):
            make_known_obstacle_mission(config(), parameters)

    def test_same_xy_cylinder_is_ignored_above_its_full_envelope(self):
        data = config()
        data['路线']['路径点_米'] = [[0.,0.,3.],[8.,0.,3.]]
        mission,_ = make_known_obstacle_mission(data,payload())
        np.testing.assert_array_equal(mission.path, [[0.,0.,3.],[8.,0.,3.]])
        np.testing.assert_array_equal(mission.initial_position,[0.,0.,3.])

if __name__ == '__main__':
    unittest.main()
