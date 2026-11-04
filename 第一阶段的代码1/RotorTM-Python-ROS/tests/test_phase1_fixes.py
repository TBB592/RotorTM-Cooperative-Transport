import unittest,sys
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1];sys.path[:0]=[str(R/'rotor_tm_utils/src'),str(R/'rotor_tm_sim/src/rotor_tm_sim')]
from rotor_tm_utils.coupled_mechanics import endpoint_body,cable_direction_state
from bounded_actuator import QuadWrenchActuator
class PhaseFixTests(unittest.TestCase):
 def test_endpoint_center_and_inertia_preserve_mass_moments(self):
  mass,c,I,rho=endpoint_body(2,np.eye(3),np.array([[1.,0,0],[-1,0,0]]),np.array([.2,.1]))
  self.assertAlmostEqual(mass,2.3);np.testing.assert_allclose(c,[.1/2.3,0,0]);np.testing.assert_allclose(2*(-c)+np.sum(np.array([.2,.1])[:,None]*rho,axis=0),0,atol=1e-15)
  expected=1+.3-2.3*c[0]**2;self.assertAlmostEqual(I[1,1],expected)
  np.testing.assert_allclose(c+rho,[[1,0,0],[-1,0,0]])
 def test_direction_derivative_removes_axial_motion_and_scales_length(self):
  q,dq=cable_direction_state([0,0,-2],[.2,0,.5]);np.testing.assert_allclose(q,[0,0,-1]);np.testing.assert_allclose(dq,[.1,0,0]);self.assertAlmostEqual(q@dq,0)
 def test_direction_matches_finite_difference(self):
  p=np.array([.1,.2,-1.2]);v=np.array([.3,-.1,.1]);q,dq=cable_direction_state(p,v);h=1e-6
  a=(p+h*v)/np.linalg.norm(p+h*v);b=(p-h*v)/np.linalg.norm(p-h*v);np.testing.assert_allclose(dq,(a-b)/(2*h),atol=1e-10)
 def test_feasible_rotors_recover_requested_wrench(self):
  a=QuadWrenchActuator(.1075,4.239749,.01);forces=np.array([.8,.7,.9,.6]);w=a.B@forces
  F,M,rotor=a.apply(w[0],w[1:]);np.testing.assert_allclose(rotor,forces,atol=1e-12);np.testing.assert_allclose(np.r_[F,M],w,atol=1e-12)
 def test_infeasible_thrust_and_torque_never_bypass_rotor_limits(self):
  a=QuadWrenchActuator(.1,4.,.01);F,M,f=a.apply(4.,[1,0,0]);self.assertTrue(np.all((f>=0)&(f<=1)));np.testing.assert_allclose(np.r_[F,M],a.B@f);self.assertGreater(np.linalg.norm(np.r_[4.,1,0,0]-a.B@f),.1)
 def test_center_hover_has_zero_moment(self):
  a=QuadWrenchActuator(.1,4.,.01);F,M,f=a.apply(3,[0,0,0]);np.testing.assert_allclose(f,.75);np.testing.assert_allclose(M,0,atol=1e-15)
