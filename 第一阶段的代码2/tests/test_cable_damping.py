import sys
import unittest
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import project_paths
from cable_damping import projected_increment,tension_map


class DampingTests(unittest.TestCase):
    def test_geometry_and_margin(self):
        rng=np.random.default_rng(14)
        for _ in range(300):
            q=rng.normal(size=(3,3))
            q[:,2]=np.abs(q[:,2])+1
            q/=np.linalg.norm(q,axis=1)[:,None]
            z=np.tile([0.,0.,1.],(3,1))
            J,_=tension_map(q,z,rng.normal(size=(3,3)),45.,np.eye(3)/60.,np.full(3,65.))
            b=rng.uniform(0,60,3)
            v=rng.normal(size=3)
            T=rng.uniform(.51,200.,3)
            d=projected_increment(J,q,v,b,T,300.)
            self.assertTrue(np.all(np.abs(d)<=b+1.e-8))
            self.assertLessEqual(v@J@d,1.e-8)
            self.assertAlmostEqual(q[:,2]@J@d,0.,places=8)
            self.assertTrue(np.all(T+J@d>.5))

    def test_native_linearization(self):
        try:
            import geometry_msgs
        except ImportError:
            self.skipTest('ROS required')
        from synchronous_transport import UpstreamPlant,load_parameters,assemble_feedback
        from force_measurements import SimulatedLoadCells
        p,u=load_parameters(ROOT/'参数设置/重载张开队形研究配置/profile.json')
        plant=UpstreamPlant(p,u)
        state=plant.state
        load,qs=assemble_feedback(state,p,[np.zeros(3) for _ in range(4)])
        q=-np.array([qs[i]['xi'].ravel() for i in range(3)])
        z=np.array([qs[i]['rot'][:,2] for i in range(3)])
        J,_=tension_map(q,z,p.rho_vec_list.T,p.mass,np.linalg.inv(p.I),np.array([a.mass for a in u]))
        cells=SimulatedLoadCells()
        base=plant.model.uav_F.copy()
        def actual(du):
            plant.model.uav_F=base+du
            return np.sum(cells.sample(plant,0.).forces*q,axis=1)
        numerical=np.column_stack([.5*(actual(d)-actual(-d)) for d in np.eye(3)])
        print('RotorTM Jacobian error',np.max(abs(numerical-J)))
        np.testing.assert_allclose(numerical,J,atol=1.e-7)

    def test_invalid_sensor_and_residual_gate(self):
        from types import SimpleNamespace
        from cable_damping import CableDamping
        from mountain_profile import independent_parameters
        from spread_formation import hover_configuration
        from blind_pairs import configuration
        p,u=independent_parameters(ROOT/'参数设置/重载张开队形研究配置/profile.json')
        spec=configuration('风廊','E',version=4)['未知扰动控制']
        ctl=CableDamping(p,u,spec['差动阻尼'])
        pos,force=hover_configuration(p.rho_vec_list,p.cable_length,45.,[65.]*3,25.,9.81)
        pl=dict(vel=np.array([1.,0.,0.]),vel_des=np.zeros(3),rot=np.eye(3),omega=np.zeros(3))
        qd=[dict(xi=(p.rho_vec_list[:,i]-pos[i])/5.,rot=np.eye(3)) for i in range(3)]
        obs=SimpleNamespace(status='有效',tension=np.full(3,162.),valid=np.ones(3,bool),extra=np.zeros(3))
        base=np.linalg.norm(force,axis=1)
        np.testing.assert_array_equal(ctl.apply(0,pl,qd,obs,base),base)
        obs.extra[0]=40.
        f=ctl.apply(1.,pl,qd,obs,base)
        self.assertLess(f[0],base[0])
        self.assertLess(ctl.rows[-1][-1],0.)
        self.assertTrue(np.all(f<=ctl.cap))
        obs.valid[2]=False
        np.testing.assert_array_equal(ctl.apply(2.,pl,qd,obs,base),base)
        obs.valid[2]=True
        obs.status='窗口积累'
        np.testing.assert_array_equal(ctl.apply(3.,pl,qd,obs,base),base)

    def test_zero_margin_and_permutation(self):
        q=np.array([[.4,0.,.91],[-.2,.35,.91],[-.2,-.35,.91]])
        J=.25*np.eye(3)
        gradient=np.array([1.,-.1,-.9])
        budget=np.array([0.,20.,50.])
        T=np.array([.6,100.,15.])
        d=projected_increment(J,q,gradient,budget,T,300.)
        self.assertEqual(d[0],0.)
        np.testing.assert_allclose(projected_increment(J,q,gradient,budget*0,T,300.),0.)
        order=np.array([1,2,0])
        perm=projected_increment(J[order][:,order],q[order],gradient[order],budget[order],T[order],300.)
        np.testing.assert_allclose(perm,d[order])
        self.assertGreater(np.linalg.norm(d),0.)

    def test_method_switch_keeps_other_parameters_fixed(self):
        from blind_pairs import configuration
        for case in ('静风','风廊','误报','强风'):
            base=configuration(case,'E',version=3)
            trial=configuration(case,'E',version=4)
            trial['未知扰动控制'].pop('差动阻尼')
            trial['未知扰动控制']['版本']=3
            self.assertEqual(base,trial)
