import unittest,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]));import project_paths
from recorded_geometry import recorded_mechanism
class GeometryTests(unittest.TestCase):
 def test_effective_parameters_override_yaml_without_changing_snapshot(self):
  c={'参数':{'mechanism':{'rho':[{'x':1.4,'y':0,'z':.5}],'cable_length':[5.],'robot_list':['a']}},'实际生效参数':{'真实生效参数':{'吊点相对质心_米':[[1.3,0,.5]],'绳长_米':[6.]}}}
  m=recorded_mechanism(c);self.assertEqual(m['rho'][0]['x'],1.3);self.assertEqual(m['cable_length'],[6.]);self.assertEqual(c['参数']['mechanism']['cable_length'],[5.])
if __name__=='__main__':unittest.main()
