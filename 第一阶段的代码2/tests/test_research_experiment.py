import unittest,sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]));import project_paths
from research_experiment import modify_parameters
from basic_transport import BasicMission
class ResearchTests(unittest.TestCase):
 def test_point_mass_changes_com_and_inertia(self):
  p=SimpleNamespace(mass=45.,I=np.diag([37.5,63.75,93.75]),rho_vec_list=np.array([[1.4,-.7,-.7],[0,1.2,-1.2],[.5,.5,.5]]),vehicle_geometry={},cable_length=np.array([5.,5.,5.]))
  old=p.rho_vec_list.copy();modify_parameters(p,[],{'配重质量_千克':5.,'配重位置_米':[1.,0.,0.]})
  self.assertAlmostEqual(p.mass,50.);np.testing.assert_allclose(p.rho_vec_list,old-np.array([[.1],[0],[0]]));self.assertAlmostEqual(p.I[1,1],68.25);self.assertEqual(p.P.shape,(6,9))
 def test_gain_design_includes_motor_lag_margin(self):
  from research_experiment import configure_bandwidth
  u=SimpleNamespace(I=np.diag([2.,3.,4.]))
  configure_bandwidth([u],{'姿态自然频率_弧度每秒':8.,'阻尼比':1.,'绳向自然频率_弧度每秒':2.})
  np.testing.assert_allclose(np.diag(u.Kpe),[128.,192.,256.]);np.testing.assert_allclose(np.diag(u.Kde),[32.,48.,64.])
  self.assertTrue(np.all(np.diag(u.Kde)>.05*np.diag(u.Kpe)))
 def test_outer_bandwidth_and_integral_margin(self):
  from research_experiment import configure_outer_bandwidth
  p=SimpleNamespace(I=np.diag([2.,3.,4.]))
  configure_outer_bandwidth(p,{'载荷位置频率_弧度每秒':.4,'载荷姿态频率_弧度每秒':.4})
  np.testing.assert_allclose(np.diag(p.Kp),.16);self.assertGreater(p.Kd[0,0]*p.Kp[0,0],.02)
 def test_smooth_roundtrip_and_hold(self):
  m=BasicMission();np.testing.assert_allclose(m.sample(0)[0],0);np.testing.assert_allclose(m.sample(4)[0],[1,0,0]);np.testing.assert_allclose(m.sample(m.duration)[0],0)
  for t in [0,4,8,m.duration]:
   np.testing.assert_allclose(m.sample(t)[1],0,atol=1e-10);np.testing.assert_allclose(m.sample(t)[2],0,atol=1e-10)
if __name__=='__main__':unittest.main()
