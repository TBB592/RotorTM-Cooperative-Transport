
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import importlib.util
import unittest
import numpy as np


@unittest.skipUnless(importlib.util.find_spec('casadi') and importlib.util.find_spec('rospy'), '需要WSL的CasADi和ROS')
class CoupledModelTests(unittest.TestCase):
    def setUp(self):
        from synchronous_transport import BASE,load_parameters,UpstreamPlant
        from coupled_prediction import CoupledPrediction
        self.p,self.u=load_parameters(BASE/'参数设置/论文参考三机科研平台_代理参数/profile.json')
        self.plant=UpstreamPlant(self.p,self.u)
        self.model=CoupledPrediction(self.p,self.u)

    def test_hover_equilibrium_and_positive_tension(self):
        state=self.model.pack(self.plant.state)
        force=np.column_stack([np.zeros(3),np.zeros(3),self.plant.model.uav_F]).ravel()
        out=self.model.evaluate(state,force)
        np.testing.assert_allclose(out['derivative'],0,atol=1e-9)
        self.assertTrue(np.all(out['tensions']>0))
        np.testing.assert_allclose(self.model.step(state,force),state,atol=1e-9)

    def test_coupled_derivatives_match_upstream_for_consistent_states(self):
        from scipy.spatial.transform import Rotation
        from constrained_allocation import skew
        p=self.p;full=self.plant.state.copy()
        rotation=Rotation.from_rotvec([.02,-.01,.015]);R=rotation.as_matrix()
        full[6:10]=rotation.as_quat()[[3,0,1,2]];full[10:13]=[.03,-.02,.01]
        forces=[]
        for i in range(3):
            xi=np.array([.015*(i+1),-.01,-1.]);xi/=np.linalg.norm(xi)
            d=np.array([.01,-.02,0.]);d-=xi*(xi@d)
            full[13*(i+1):13*(i+1)+3]=full[:3]+R@p.rho_vec_list[:,i]-p.cable_length[i]*xi
            full[13*(i+1)+3:13*(i+1)+6]=full[3:6]+R@np.cross(full[10:13],p.rho_vec_list[:,i])-p.cable_length[i]*d
            f=np.array([.1,-.05,10.5+i*.02]);forces.append(f)
            z=f/np.linalg.norm(f);a=np.cross([0,1,0],z);a/=np.linalg.norm(a)
            rq=Rotation.from_matrix(np.column_stack([a,np.cross(z,a),z]))
            full[13*(i+1)+6:13*(i+1)+10]=rq.as_quat()[[3,0,1,2]]
        self.plant.model.uav_F=np.linalg.norm(forces,axis=1)
        self.plant.derivative(0,full)  # Original wrapper caches attachment acceleration.
        dx=self.plant.derivative(0,full)
        predicted=self.model.evaluate(self.model.pack(full),np.asarray(forces).ravel())['derivative']
        np.testing.assert_allclose(predicted[:13],dx[:13],atol=1e-8)
        alpha=dx[10:13];omega=full[10:13]
        for i in range(3):
            attach=dx[3:6]+R@(skew(alpha)+skew(omega)@skew(omega))@p.rho_vec_list[:,i]
            expected=(attach-dx[13*(i+1)+3:13*(i+1)+6])/p.cable_length[i]
            np.testing.assert_allclose(predicted[13+6*i+3:13+6*i+6],expected,atol=1e-8)

    def test_nmpc_hover_solution_is_feasible(self):
        from coupled_nmpc import CoupledNMPC
        from figure_eight import HoldReference
        solver=CoupledNMPC(self.p,self.u,horizon=5,jit=False)
        r=solver.command(self.plant.state,HoldReference(),0)
        self.assertLess(r['violation'],1e-5)
        self.assertTrue(np.all(r['tensions']>0))
        self.assertLess(r['force_error'],1e-3)
        class OffsetReference:
            def sample(self,t):
                return np.array([.05,0,0]),np.zeros(3),np.zeros(3),np.zeros(3)
        commanded=solver.command(self.plant.state,OffsetReference(),.1)
        self.assertGreater(commanded['forces'][:,0].sum(),.01)
        self.assertLess(commanded['violation'],1e-4)
        self.assertTrue(np.all(np.linalg.norm(commanded['forces'],axis=1)<=solver.limits+1e-5))
        self.assertTrue(np.all(np.linalg.norm(commanded['forces']-r['forces'],axis=1)<=2*solver.dt+1e-5))
        import copy
        wrong=copy.copy(self.p);wrong.mass*=1.15
        with self.assertRaises(ValueError):solver.reset(wrong,self.u)
        solver.reset(self.p,self.u)
        self.assertIsNone(solver.last)

    def test_expanded_solver_keeps_constraints(self):
        from coupled_nmpc import CoupledNMPC
        from figure_eight import HoldReference
        solver=CoupledNMPC(self.p,self.u,curvature='exact',expand=True)
        r=solver.command(self.plant.state,HoldReference(),0)
        self.assertLess(r['violation'],1e-5)
        self.assertTrue(solver.configuration()['符号展开'])
        self.assertIn('精确',solver.configuration()['Hessian'])

    def test_disturbance_parameter_preserves_nominal_and_sensitivity(self):
        x=self.model.pack(self.plant.state)
        f=np.column_stack([np.zeros(3),np.zeros(3),self.plant.model.uav_F]).ravel()
        nominal=self.model.evaluate(x,f)
        zero=self.model.evaluate(x,f,disturbance=np.zeros(3))
        np.testing.assert_allclose(zero['derivative'],nominal['derivative'])
        G=np.asarray(self.model.force_sensitivity(x,f))
        for i in range(3):
            w=np.eye(3)[i]*1e-5
            d=self.model.evaluate(x,f,disturbance=w)['derivative']
            np.testing.assert_allclose((d[3:6]-nominal['derivative'][3:6])/1e-5,G[:,i],atol=1e-7)

    def test_initial_noise_does_not_make_future_separation_impossible(self):
        # Synthetic estimator-error fixture, not a flight result.
        from synchronous_transport import load_parameters,UpstreamPlant,BASE
        from coupled_nmpc import CoupledNMPC
        from figure_eight import HoldReference
        p,u=load_parameters(BASE/'参数设置/三机刚性箱体_级联带宽设计/profile.json')
        plant=UpstreamPlant(p,u);x=plant.state.copy()
        direction=x[26:29]-x[13:16];direction/=np.linalg.norm(direction)
        x[13:16]+=.0065*direction;x[26:29]-=.0065*direction
        solver=CoupledNMPC(p,u,expand=True,curvature='gauss-newton',warm_start=True)
        result=solver.command(x,HoldReference(),0)
        self.assertLess(result['violation'],1e-4)
        positions=solver.model.evaluate(solver.model.pack(x),solver.hover)['uav_positions']
        self.assertLess(np.linalg.norm(positions[0]-positions[1]),.35)
        for k in range(1,solver.N+1):
            positions=solver.model.evaluate(result['states'][:,k],result['inputs'][:,min(k,solver.N-1)])['uav_positions']
            self.assertGreaterEqual(min(np.linalg.norm(positions[i]-positions[j]) for i in range(3) for j in range(i)),.35-1e-5)
