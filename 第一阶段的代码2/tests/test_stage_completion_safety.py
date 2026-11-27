import csv
import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import project_paths
from assess_stage_completion import evaluate
from corridor_environment import CorridorEnvironment


class StageSafetyTests(unittest.TestCase):
    def test_online_screening_uses_configured_center_distance(self):
        state = np.zeros(39)
        state[[6, 19, 32]] = 1.
        state[13:16] = [0., 0., 2.]
        state[26:29] = [4.3, 0., 2.]
        p = SimpleNamespace(
            nquad=2, rho_vec_list=np.zeros((3, 2)),
            control_constraints={'中心距离下限_米': 4.5},
        )
        env = CorridorEnvironment({'障碍包围盒_米': []})
        self.assertTrue(env.collision(state, p, 2.136, .5))

    def evaluate_run(self, clock_shift=2., omitted_force_index=None, center_limit=0., failed=False, slack_index=None):
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary)

            def write(name, header, rows):
                with (folder / name).open('w', encoding='utf-8-sig', newline='') as f:
                    writer = csv.writer(f)
                    writer.writerow(header)
                    writer.writerows(rows)

            t = np.arange(61) / 20
            p1, p2 = [0., 0., 2.], [4.3, 0., 2.]
            q = [1, 0, 0, 0]
            xyz = ['载荷实际'+a+'_米' for a in 'XYZ'] + ['载荷参考'+a+'_米' for a in 'XYZ']
            velocities = ['载荷实际速度'+a+'_米每秒' for a in 'XYZ']
            quat = ['载荷四元数'+a+'_无量纲' for a in ['qw','qx','qy','qz']]
            uavs = [f'无人机{i}位置{a}_米' for i in [1, 2] for a in 'XYZ']
            write('中文采样数据.csv', ['任务时间_秒']+xyz+velocities+quat+uavs,
                  [[ti, *([0]*9), *q, *p1, *p2] for ti in t])
            state = [0]*6+q+[0]*3+p1+[0]*3+q+[0]*3+p2+[0]*3+q+[0]*3
            write('原生物理状态.csv',
                  ['任务时间_秒','物理时间_秒']+[f'原版状态向量第{i}项' for i in range(39)]+['无人机1绳索松弛','无人机2绳索松弛'],
                  [[ti, ti+clock_shift, *state, int(i==slack_index), 0] for i,ti in enumerate(t)])
            write('挂点测力反馈.csv',
                  ['物理时间_秒']+[f'吊点{i}仿真真值受力{a}_牛' for i in [1, 2] for a in 'XYZ'],
                  [[ti+clock_shift, 0,0,3,0,0,3] for i,ti in enumerate(t) if i!=omitted_force_index])
            write('控制误差诊断.csv', ['任务时间_秒','无人机1绳向误差_度','无人机2绳向误差_度'],
                  [[ti,0,0] for ti in t])
            cfg = {'任务':{'总任务时间_秒':3.}, '真实参数组':{'构型':{'n':2},
                '几何':{'无人机保守球半径_米':2.136}, '控制约束':{'中心距离下限_米':center_limit}},
                '实际生效参数':{'真实生效参数':{'吊点相对质心_米':[[0,0,0],[0,0,0]]}}}
            result = {'异常':'保护停止' if failed else None, '最大位置误差_米':0.,
                      '载荷倾角峰值_度':0., '总推力裁剪次数':0, '上游源码未改变':True}
            for name,data in [('初始参数与来源.json',cfg), ('结果摘要.json',result), ('原生物理推进记录.json', {'事件':[]})]:
                (folder / name).write_text(json.dumps(data, ensure_ascii=False), encoding='utf-8')
            return evaluate(folder)

    def test_offline_uses_recorded_physical_clock_not_fixed_prewarm(self):
        self.assertTrue(self.evaluate_run(clock_shift=13.2)['通过'])

    def test_missing_force_sample_prevents_pass(self):
        self.assertFalse(self.evaluate_run(omitted_force_index=25)['通过'])

    def test_offline_applies_same_center_distance_limit(self):
        self.assertFalse(self.evaluate_run(center_limit=4.5)['通过'])

    def test_full_record_with_aborted_summary_fails(self):
        self.assertFalse(self.evaluate_run(failed=True)['通过'])

    def test_logged_slack_cannot_pass_positive_tension_check(self):
        self.assertFalse(self.evaluate_run(slack_index=25)['通过'])


if __name__ == '__main__':
    unittest.main()
