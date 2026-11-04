import sys,unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rotor_tm_sim/src/rotor_tm_sim'))
from flexible_cables import CableParameters,FlexibleTransport,segment_forces

def model(gravity=9.81,substep=.00025):
    p=SimpleNamespace(mass=.278,I=np.diag([.00625,.00625,.01246]),rho_vec_list=np.array([[-.154,.3083,-.154],[-.267,0,.267],[.01125,.01125,.01125]]),cable_length=np.ones(3),grav=gravity)
    u=[SimpleNamespace(mass=.25,I=np.diag([.000601,.000589,.001076])) for _ in range(3)]
    return FlexibleTransport(p,u,CableParameters(max_substep=substep))

class CablePhysics(unittest.TestCase):
    def test_compressed_segment_cannot_push(self):
        points=np.array([[[0.,0,0],[.8,0,0]]]); v=np.zeros_like(points)
        forces,tensions=segment_forces(points,v,np.array([[1.]]),200,.15)
        np.testing.assert_allclose(tensions,0);np.testing.assert_allclose(forces,0)
    def test_known_elongation_and_reciprocal_endpoint_forces(self):
        points=np.array([[[0.,0,0],[1.01,0,0]]]);v=np.zeros_like(points)
        forces,t=segment_forces(points,v,np.array([[1.]]),200,.15)
        np.testing.assert_allclose(t,[[2.]],atol=1e-10)
        np.testing.assert_allclose(forces[0,0],[2,0,0]);np.testing.assert_allclose(forces.sum(axis=1),0)
    def test_shortening_damper_cannot_create_negative_tension(self):
        points=np.array([[[0.,0,0],[1.001,0,0]]]);v=np.zeros_like(points);v[0,1,0]=-20
        _,t=segment_forces(points,v,np.array([[1.]]),200,.15)
        self.assertGreaterEqual(float(t.min()),0)
    def test_mass_is_not_lost_at_fixed_endpoints(self):
        m=model();expected=.278+3*.25+3*.006
        self.assertAlmostEqual(m.total_mass,expected,places=12)
    def test_internal_forces_preserve_total_linear_momentum(self):
        m=model(gravity=0);s=m.state.copy();s[52+1]=.015
        derivative=m.derivative(s,np.zeros(3),np.zeros((3,3)),np.zeros(3))
        b=derivative[:52].reshape(4,13);n=derivative[52:].reshape(3,5,6)
        result=(m.body_masses[:,None]*b[:,3:6]).sum(axis=0)+(m.node_masses[:,:,None]*n[:,:,3:6]).sum(axis=(0,1))
        np.testing.assert_allclose(result,0,atol=1e-10)
    def test_gravity_accelerates_mass_and_does_not_require_fake_sag(self):
        m=model();s=m.state.copy();s[52:].reshape(3,5,6)[:,:,0]+=0.01
        d=m.derivative(s,np.zeros(3),np.zeros((3,3)),np.zeros(3))
        b=d[:52].reshape(4,13);n=d[52:].reshape(3,5,6)
        net=(m.body_masses[:,None]*b[:,3:6]).sum(0)+(m.node_masses[:,:,None]*n[:,:,3:6]).sum((0,1))
        np.testing.assert_allclose(net,[0,0,-m.total_mass*9.81],atol=1e-8)
    def test_substep_convergence_and_finite_state(self):
        a=model(substep=.00025);b=model(substep=.000125)
        force=np.full(3,a.total_mass*9.81/3)
        for _ in range(3):
            a.step(.01,force,np.zeros((3,3)),np.array([.1,0,0]))
            b.step(.01,force,np.zeros((3,3)),np.array([.1,0,0]))
        self.assertTrue(np.isfinite(a.state).all())
        np.testing.assert_allclose(a.state[:52],b.state[:52],atol=2e-5,rtol=1e-4)
    def test_render_vertices_are_actual_integrated_nodes(self):
        m=model();s=m.state.copy();s[52+1]=.027;m.state=s
        info=m.diagnostics()
        self.assertAlmostEqual(info['points'][0,1,1],.027)
        self.assertEqual(info['points'].shape,(3,7,3))

if __name__=='__main__':unittest.main()
