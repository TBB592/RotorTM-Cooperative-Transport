import sys, unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rotor_tm_sim/src/rotor_tm_sim'))
from flexible_cables import CableParameters, FlexibleTransport
from test_flexible_cables import model
from cable_geometry import cable_curve
class LightweightTests(unittest.TestCase):
 def test_slack_geometry_length_and_endpoints(self):
  a=np.array([0.,0.,0.]);b=np.array([.8,0.,.3]);p=cable_curve(a,b,1.2,501)
  np.testing.assert_allclose(p[[0,-1]],[a,b],atol=1e-10)
  self.assertAlmostEqual(np.linalg.norm(np.diff(p,axis=0),axis=1).sum(),1.2,places=4)
  self.assertLess(p[:,2].min(),0)
 def test_taut_geometry_is_straight(self):
  p=cable_curve(np.zeros(3),np.array([0,0,1.01]),1.,21)
  np.testing.assert_allclose(p[:,2],np.linspace(0,1.01,21));np.testing.assert_allclose(p[:,:2],0)
 def test_vertical_slack_has_correct_length(self):
  p=cable_curve(np.zeros(3),np.array([0,0,.8]),1.2,501)
  self.assertAlmostEqual(np.linalg.norm(np.diff(p,axis=0),axis=1).sum(),1.2,places=4)
 def test_single_element_has_no_internal_nodes_and_finite_steps(self):
  old=model();from types import SimpleNamespace
  payload=SimpleNamespace(mass=.278,I=np.diag([.00625,.00625,.01246]),rho_vec_list=old.rho.T,cable_length=np.ones(3),grav=9.81)
  uavs=[SimpleNamespace(mass=.25,I=np.diag([.000601,.000589,.001076])) for _ in range(3)]
  m=FlexibleTransport(payload,uavs,CableParameters(segments=1,axial_rigidity=500,axial_viscosity=5,max_substep=.001))
  self.assertEqual(m.state.size,52);self.assertAlmostEqual(m.total_mass,1.046)
  force=m.body_masses[1:]*9.81+m.diagnostics()['top_tension']
  for _ in range(10): m.step(.01,force,np.zeros((3,3)))
  self.assertTrue(np.isfinite(m.state).all());self.assertLess(np.max(np.abs(m.state[:3]-[0,0,1])),.001)
if __name__=='__main__':unittest.main()
