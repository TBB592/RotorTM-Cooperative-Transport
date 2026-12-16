import json
import sys
from types import SimpleNamespace
from contextlib import redirect_stdout
from io import StringIO
from unittest.mock import patch
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
from large_ground_cycle import Motion, HoldGate
import large_mountain_ground_cycle as mountain
from data_paths import new_run_directory

class LargeGroundCycleTests(unittest.TestCase):
    def test_transport_reference_is_stationary_at_boundaries(self):
        m=Motion(np.array([1.,2.,3.]),np.array([4.,5.,6.]),8.)
        np.testing.assert_allclose(m.sample(0)[0], [1,2,3])
        np.testing.assert_allclose(m.sample(8)[0], [4,5,6])
        for t in (-1.,0.,8.,9.):
            np.testing.assert_allclose(m.sample(t)[1:], 0.)
        self.assertGreater(m.sample(4)[1][0], 0.)

    def test_formation_reference_continues_lift_and_preserves_offsets(self):
        offsets=np.array([[1.,0.,4.],[-.5,1.,4.],[-.5,-1.,4.]])
        start=np.array([2.,3.,6.])
        lift=Motion(np.zeros_like(offsets),start+offsets,24.)
        route=Motion(start,start+[4.,2.,3.],10.)
        mission=SimpleNamespace(sample=lambda t: (*route.sample(t),np.zeros(3)))
        np.testing.assert_allclose(mountain.formation_reference(mission,0.,offsets),
                                   lift.sample(24.),atol=1e-12)
        p,v,a=mountain.formation_reference(mission,3.,offsets)
        center,speed,acceleration=route.sample(3.)
        np.testing.assert_allclose(p-center,offsets)
        for i in range(3):
            np.testing.assert_allclose(v[i],speed)
            np.testing.assert_allclose(a[i],acceleration)

    def test_touchdown_gate_requires_every_vehicle_supported(self):
        gate=HoldGate(3)
        self.assertFalse(gate.update([True,True,True]))
        self.assertFalse(gate.update([True,True,False]))
        self.assertFalse(gate.update([True,True,True]))
        self.assertFalse(gate.update([True,True,True]))
        self.assertTrue(gate.update([True,True,True]))

    def test_main_launcher_runs_combined_condition_once_and_keeps_a_failed_replay(self):
        folder=Path('recorded_mountain_run')
        result={'通过':False,'任务采样数':3}
        with patch.object(sys,'argv',['large_mountain_ground_cycle.py','--view']), \
             patch.dict(sys.modules,{'mujoco':object()}), \
             patch.object(mountain,'integrated_run',return_value=(folder,result)) as run, \
             patch.object(mountain,'replay_mountain') as replay, redirect_stdout(StringIO()):
            self.assertEqual(mountain.main(),2)
            run.assert_called_once_with(sys.modules['mujoco'],'noise_delay_actuator',6100,False,takeoff_controller='baseline',stress='nominal',shutdown_profile='linear',pickup_profile='direct',physics_dt=.002)
            replay.assert_called_once_with(sys.modules['mujoco'],folder)



    def test_joint_candidate_launcher_uses_first_prespecified_seed_and_replays_result(self):
        path=Path(__file__).resolve().parents[1]/'复验山地联合工况.cmd'
        calls=[line for line in path.read_text(encoding='utf-8').splitlines()
               if 'large_mountain_ground_cycle.py"' in line]
        self.assertEqual(len(calls),1)
        args=calls[0].split('large_mountain_ground_cycle.py"',1)[1].split()
        folder=Path('recorded_joint_run')
        result={'通过':True,'任务采样数':3}
        with patch.object(sys,'argv',['large_mountain_ground_cycle.py',*args]), \
             patch.dict(sys.modules,{'mujoco':object()}), \
             patch.object(mountain,'integrated_run',return_value=(folder,result)) as run, \
             patch.object(mountain,'replay_mountain') as replay, redirect_stdout(StringIO()):
            self.assertEqual(mountain.main(),0)
            run.assert_called_once_with(sys.modules['mujoco'],'noise_delay_actuator',6600,False,
                                        takeoff_controller='preview_matched',stress='combined',
                                        shutdown_profile='septic',pickup_profile='direct',physics_dt=.002)
            replay.assert_called_once_with(sys.modules['mujoco'],folder)

    def test_run_logging_can_use_one_numbered_directory_without_a_published_copy(self):
        with TemporaryDirectory() as workspace, patch('simple_results.publish_safely') as publish:
            root=Path(workspace)/'数据'
            folder=new_run_directory(root,'大机山地起降',publish=False)
            self.assertEqual(folder.parent,root/'05_其他实验'/'大机山地起降')
            self.assertTrue(folder.name.startswith('第0001次_'))
            self.assertTrue(folder.is_dir())
            publish.assert_not_called()


    def test_actuator_matched_attitude_gains_follow_lag_and_keep_original_craft(self):
        inertia=np.diag([2.,3.,4.])
        craft=SimpleNamespace(I=inertia,Kpe=11.*np.eye(3),Kde=5.*np.eye(3))
        matched,=mountain.actuator_matched_craft([craft],.05)
        self.assertIs(matched.I,inertia)
        self.assertIsNot(matched,craft)
        rate=1./.15
        np.testing.assert_allclose(matched.Kpe,.05*rate**3*inertia)
        np.testing.assert_allclose(matched.Kde,3.*.05*rate**2*inertia)
        np.testing.assert_allclose(craft.Kpe,11.*np.eye(3))

    def test_collision_snapshot_captures_guard_sample_even_when_csv_ends_before_it(self):
        try:
            import mujoco
        except ImportError:
            self.skipTest('MuJoCo is required for the actual collision sample')
        with TemporaryDirectory() as workspace, \
             patch.object(mountain,'new_run_directory',return_value=Path(workspace)), \
             patch.object(mountain,'write_summary_plot'):
            folder,result=mountain.integrated_run(mujoco,'noise_delay_actuator',6100)
            self.assertFalse(result['通过'])
            path=folder/'停机瞬间.json'
            self.assertTrue(path.is_file())
            snapshot=json.loads(path.read_text(encoding='utf-8'))
            self.assertAlmostEqual(snapshot['时间_秒'],result['最后时间_秒'])
            with np.load(folder/'积分姿态回放.npz') as replay:
                self.assertLess(replay['time'][-1],snapshot['时间_秒'])
            contacts=[c for c in snapshot['有效物理接触'] if c['非预期接触']]
            self.assertTrue(any(set(c['两侧几何'])=={'payload','uav2'} for c in contacts))
            self.assertEqual(len(snapshot['各体状态']['uav2']['姿态四元数WXYZ']),4)


if __name__=='__main__':
    unittest.main()
