import sys,unittest
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'experiments/stage1'))
from proposal_phase1_core import RigidQuad,IdealWrenchActuator,static_vertical_equilibrium
class ProposalPhaseOneTests(unittest.TestCase):
 def test_unloaded_free_fall_and_hover_are_integrated(self):
  m=RigidQuad(.25,np.diag([.001,.001,.002]));m.step(.1,0,np.zeros(3),.001)
  self.assertAlmostEqual(m.state[2],1-.5*9.81*.1**2,places=10)
  m=RigidQuad(.25,np.diag([.001,.001,.002]));m.step(.1,.25*9.81,np.zeros(3),.001)
  np.testing.assert_allclose(m.state[:6],[0,0,1,0,0,0],atol=1e-12)
 def test_positive_roll_torque_rotates_then_pushes_negative_world_y(self):
  m=RigidQuad(.25,np.diag([.001,.001,.002]));m.step(.02,.25*9.81,np.array([.001,0,0]),.001)
  self.assertGreater(m.state[7],0);self.assertGreater(m.state[10],0);self.assertLess(m.state[4],0)
 def test_actuator_limits_force_and_does_not_set_state(self):
  a=IdealWrenchActuator([4.]);f,m=a.apply([-2],[[.1,0,0]]);np.testing.assert_array_equal(f,[0])
  f,m=a.apply([5],[[.1,0,0]]);np.testing.assert_array_equal(f,[4]);np.testing.assert_array_equal(m,[[.1,0,0]])
 def test_static_solution_balances_eccentric_geometry(self):
  rho=np.array([[-.18,-.267,.01],[.2823,0,.01],[-.18,.267,.01]])
  T=static_vertical_equilibrium(.34,rho,9.81)
  self.assertTrue(np.all(T>0));self.assertAlmostEqual(T.sum(),.34*9.81,places=12)
  np.testing.assert_allclose(np.cross(rho,T[:,None]*np.array([0,0,1])).sum(0),0,atol=1e-12)
 def test_infeasible_com_outside_support_polygon_rejected(self):
  with self.assertRaises(ValueError):static_vertical_equilibrium(.3,np.array([[1,0,0],[2,1,0],[2,-1,0]]),9.81)

 def test_unloaded_rhs_matches_existing_uav_equations_without_cable_force(self):
  from proposal_phase1_core import configurations,rigid_rhs
  from flexible_cables import segment_forces
  m,_,_,_=configurations();b=m.geometry()[0];b[1,10:13]=[.01,.02,.03]
  F=np.array([3.,3.,3.]);M=np.full((3,3),.0001)
  coupled=m.derivative(m.state,F,M)[:m.body_size].reshape(4,13)[1].copy()
  _,_,_,points,vel,_=m.geometry()
  forces,_=segment_forces(points,vel,m.rest_lengths,m.parameters.axial_rigidity,m.parameters.axial_viscosity)
  coupled[3:6]-=forces[0,-1]/m.body_masses[1]
  free=rigid_rhs(b[1],m.body_masses[1],m.inertias[1],F[0],M[0])
  np.testing.assert_allclose(free,coupled,atol=1e-12)
