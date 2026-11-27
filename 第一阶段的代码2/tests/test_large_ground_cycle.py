import sys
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
            run.assert_called_once_with(sys.modules['mujoco'],'noise_delay_actuator',6100,False)
            replay.assert_called_once_with(sys.modules['mujoco'],folder)


    def test_run_logging_can_use_one_numbered_directory_without_a_published_copy(self):
        with TemporaryDirectory() as workspace, patch('simple_results.publish_safely') as publish:
            root=Path(workspace)/'数据'
            folder=new_run_directory(root,'大机山地起降',publish=False)
            self.assertEqual(folder.parent,root/'05_其他实验'/'大机山地起降')
            self.assertTrue(folder.name.startswith('第0001次_'))
            self.assertTrue(folder.is_dir())
            publish.assert_not_called()


if __name__=='__main__':
    unittest.main()
