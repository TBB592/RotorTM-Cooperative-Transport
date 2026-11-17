
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import unittest
import numpy as np
from transport_mission import TransportMission

class MissionTests(unittest.TestCase):
    def test_endpoints_and_rest(self):
        m=TransportMission(20,5,2,1,3)
        for t,want in [(0,[0,0,0]),(m.duration,[20,20,0])]:
            p,v,a,j=m.sample(t)
            np.testing.assert_allclose(p,want,atol=1e-9)
            np.testing.assert_allclose(v,0,atol=1e-9)
            np.testing.assert_allclose(a,0,atol=1e-9)
    def test_c2_connections(self):
        m=TransportMission(20,5,2,1,3)
        for t in np.cumsum(m.times)[:-1]:
            for left,right in zip(m.sample(t-1e-7)[:3],m.sample(t+1e-7)[:3]):
                np.testing.assert_allclose(left,right,atol=1e-5)
    def test_limits_and_achieved_speed_are_reported(self):
        m=TransportMission(20,5,10,1,3)
        values=[m.sample(t) for t in np.linspace(0,m.motion_duration,10001)]
        self.assertLessEqual(max(np.linalg.norm(x[1]) for x in values),10.00001)
        self.assertLessEqual(max(np.linalg.norm(x[2]) for x in values),1.00001)
        self.assertLess(m.summary()['参考峰值速度_米每秒'],10)
    def test_relative_profile_survives_child_workdir(self):
        import os,json,tempfile
        from pathlib import Path
        from run_literature_baseline import load_external_profile
        # Windows relpath requires a common drive; this tests relative profiles, not cross-drive paths.
        with tempfile.TemporaryDirectory(dir=Path.cwd()) as tmp:
            root=Path(tmp);(root/'payload.yaml').write_text('mass: 1')
            (root/'profile.json').write_text(json.dumps({'文件':{'payload':'payload.yaml'}}))
            relative=Path(os.path.relpath(root/'profile.json'))
            profile,paths,folder=load_external_profile(relative)
            self.assertTrue(folder.is_absolute())
            self.assertEqual(paths['payload'].read_text(),'mass: 1')
            self.assertTrue(paths['payload'].is_absolute())
    def test_archived_transport_reference_can_reach_requested_ten(self):
        import json
        from pathlib import Path
        task=json.loads((Path(__file__).resolve().parents[1]/'参数设置/运输任务/历史10米每秒任务_20261101.json').read_text(encoding='utf-8'))
        m=TransportMission(task['单边距离_米'],task['拐角尺度_米'],task['请求峰值速度_米每秒'],task['加速度限制_米每二次方秒'],task['终点保持_秒'])
        self.assertGreaterEqual(m.peak_speed,9.9)
        self.assertLessEqual(m.peak_acceleration,2.)
        midpoint=m.sample(m.times[0]*.5)[0]
        self.assertAlmostEqual(midpoint[1],0.)
        curve_mid=m.sample(m.times[0]+m.times[1]*.5)[0]
        self.assertGreater(curve_mid[1],0.)
        np.testing.assert_allclose(m.sample(m.duration)[1],0.,atol=1e-9)
    def test_current_task_uses_low_speed_reference_limits(self):
        import json
        from pathlib import Path
        task=json.loads((Path(__file__).resolve().parents[1]/'参数设置/运输任务/当前运输任务.json').read_text(encoding='utf-8'))
        self.assertEqual(task['请求峰值速度_米每秒'],1.)
        self.assertEqual(task['加速度限制_米每二次方秒'],.5)
        from figure_eight import FigureEightMission
        self.assertEqual(task['类型'],'八字')
        m=FigureEightMission(task['X幅值_米'],task['Y幅值_米'],1.,.5,task['jerk限制_米每三次方秒'],task['完整八字圈数'],task['终点保持_秒'])
        self.assertLessEqual(m.summary()['参考峰值速度_米每秒'],1.000001)
        self.assertLessEqual(m.summary()['参考峰值加速度_米每二次方秒'],.5)
    def test_invalid_input(self):
        for args in [(0,5,2,1,3),(20,25,2,1,3),(20,5,-1,1,3),(20,5,2,0,3),(20,5,float('nan'),1,3)]:
            with self.assertRaises(ValueError):TransportMission(*args)

if __name__=='__main__':unittest.main()
