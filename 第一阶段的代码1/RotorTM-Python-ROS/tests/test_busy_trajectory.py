import sys,unittest
from pathlib import Path
from types import SimpleNamespace
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'rotor_tm_traj/traj'))
from traj_node import traj_node
class BusyTrajectoryTests(unittest.TestCase):
 def test_busy_requests_report_failure_and_keep_current_trajectory(self):
  for method in ['circle_traj_cb','circle_with_rot_body_traj_cb','line_traj_cb','min_derivative_line_traj_cb','step_input_cb']:
   with self.subTest(method=method):
    n=traj_node.__new__(traj_node);n.traj_start=True;n.current_traj=SimpleNamespace(finished=False);existing=n.current_traj
    response=getattr(n,method)(SimpleNamespace())
    self.assertFalse(response.success);self.assertIs(n.current_traj,existing)
if __name__=='__main__':unittest.main()