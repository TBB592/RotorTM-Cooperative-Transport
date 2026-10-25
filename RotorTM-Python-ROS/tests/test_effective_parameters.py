import sys,unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'rotor_tm_sim/src/rotor_tm_sim'),str(ROOT/'rotor_tm_control/src/rotor_tm_control')]
from test_ground_takeoff import model
from effective_parameters import match_rope_endpoint_parameters
class EffectiveParametersTests(unittest.TestCase):
 def test_controller_matches_simulated_mass_and_inertia(self):
  m=model();p=SimpleNamespace(mass=.278,I=np.diag([.00625,.00625,.01246]),rho_vec_list=np.array([[-.154,.3083,-.154],[-.267,0,.267],[.01125,.01125,.01125]]),cable_length=m.lengths)
  u=[SimpleNamespace(mass=.25) for _ in range(3)]
  match_rope_endpoint_parameters(p,u,.006)
  np.testing.assert_allclose([p.mass]+[x.mass for x in u],m.body_masses)
  np.testing.assert_allclose(p.I,m.inertias[0]);np.testing.assert_allclose(p.invI@p.I,np.eye(3),atol=1e-12)
  match_rope_endpoint_parameters(p,u,.006)
  np.testing.assert_allclose([p.mass]+[x.mass for x in u],m.body_masses)
 def test_negative_density_rejected(self):
  with self.assertRaises(ValueError):match_rope_endpoint_parameters(None,[],-1)
if __name__=='__main__':unittest.main()