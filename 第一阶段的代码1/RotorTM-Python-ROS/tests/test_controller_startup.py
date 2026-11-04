import sys,unittest
from pathlib import Path
from types import SimpleNamespace
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root/'rotor_tm_control/src'),str(root/'rotor_tm_control/src/rotor_tm_control')]
from rotor_tm_control.controller_node import controller_node
class StartupTests(unittest.TestCase):
 def test_waits_for_actual_state_before_cooperative_control(self):
  n=controller_node.__new__(controller_node)
  n.pl_params=SimpleNamespace(mechanism_type='Cable',payload_type='Rigid Body')
  n.pl={};n.qd={0:{}};n.node_id=0
  n.sim_subscriber()
if __name__=='__main__':unittest.main()
