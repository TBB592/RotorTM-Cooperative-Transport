import sys
import unittest
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import project_paths
from axial_cells import AxialCells,TensionPacket
from blind_transport import Observer
from mountain_profile import independent_parameters
from week2_trials import spec


class HealthTests(unittest.TestCase):
    def setUp(self):
        self.p,self.vehicles=independent_parameters(ROOT/'参数设置/重载张开队形研究配置/profile.json')
        self.x=np.zeros((4,13))
        self.x[:,6]=1.
        self.x[1:,:3]=self.p.rho_vec_list.T+[0,0,5.]
        self.cfg=spec('标量风廊').case_config['标量测力']
        self.q=np.tile([0.,0.,1.],(3,1))

    def test_reproducible_independent_controls(self):
        cfg=dict(self.cfg,时延_秒=0.,丢包率=.15)
        def samples(c):
            sensor=AxialCells(c,77)
            return [sensor.sample(k*.01,150*self.q,self.q,[True]*3) for k in range(100)]
        a,b,biased=samples(cfg),samples(cfg),samples(dict(cfg,偏置_牛=[1.,0.,-1.]))
        losses=0
        for r,s,t in zip(a,b,biased):
            np.testing.assert_equal(r.tension,s.tension)
            np.testing.assert_equal(r.valid,t.valid)
            np.testing.assert_allclose(t.tension,r.tension+[1.,0.,-1.],equal_nan=True)
            losses+=r.reasons.count('丢包')
        self.assertTrue(0<losses<300)
        np.testing.assert_equal(samples(dict(cfg,丢包率=0.,噪声_牛=0.))[0].tension,[150.]*3)

    def test_fault_bounds(self):
        for f in ([0,0.,1.],[4,0.,1.],[1,-.01,1.],[2,1.,1.]):
            with self.assertRaises(ValueError):
                AxialCells(dict(self.cfg,失效区间=[f]),5)

    def test_timestamp_gate(self):
        o=Observer(self.p,.2)
        for src,arrival,now,stamp in [(.1,.3,.3,.1),(.1,.21,.2,.1),(.101,.14,.14,.1),(.1,.13,.13,.14)]:
            o=Observer(self.p,.2)
            o.observe(now,stamp,self.x,TensionPacket(src,arrival,[150.]*3,[True]*3))
            self.assertFalse(o.valid.any())
            self.assertFalse(o.history)

    def test_recovery_after_loss_and_failure(self):
        for reg in (True,False):
            sensor=AxialCells(dict(self.cfg,噪声_牛=0.,丢包区间=[[1,.6,.63]],失效区间=[[2,1.,1.4]]),7)
            o=Observer(self.p,.2)
            o.regression=reg
            for k in range(180):
                t=k*.01
                f=sensor.sample(t,150*self.q,self.q,[True]*3)
                self.x[0,3]=max(0.,(k-4)*.01)
                energy=np.linalg.norm(o.extra)
                o.observe(t,max(0,k-4)*.01,self.x,f)
                if 64<=k<67 or 104<=k<144:
                    self.assertIn('丢包' if k<67 else '通道失效',o.reasons)
                    self.assertFalse(o.history)
                    self.assertEqual(o.status,'测力无效')
                    self.assertEqual(np.linalg.norm(o.filtered),0.)
                    self.assertLessEqual(np.linalg.norm(o.extra),energy+1.e-9)
                if k in (67,144):
                    self.assertEqual(o.status,'窗口积累')
                    np.testing.assert_equal(o.difference,0.)
                if k in (87,164):
                    self.assertEqual(o.status,'有效')
                    np.testing.assert_allclose(o.lead,0.)
                if k==143:
                    np.testing.assert_allclose(o.extra,0.)

    def test_regression_impulse_and_delay_prediction(self):
        o=Observer(self.p,.2)
        o.regression=True
        # x velocity ax=constant, three vertical pulls add to weight.
        for k in range(30):
            t=k*.01
            self.x[0,3]=.3*t
            o.observe(t+.04,t,self.x,TensionPacket(t,t+.04,np.full(3,147.15),[True]*3))
        self.assertAlmostEqual(o.kernel.sum(),1.)
        np.testing.assert_allclose(o.raw,[13.5,0.,0.],atol=1.e-8)
        for k in range(30,80):
            t=k*.01
            self.x[0,3]=.3*t+2.*(t-.3)**2
            prev=o.extra.copy()
            o.observe(t+.04,t,self.x,TensionPacket(t,t+.04,np.full(3,147.15),[True]*3))
            self.assertLessEqual(np.linalg.norm(o.lead),18.+1.e-8)
            self.assertLessEqual(np.linalg.norm(o.extra-prev),2.4+1.e-8)
        self.assertGreater(o.lead[0],0.)

    def test_no_charging_formation_while_observer_decays(self):
        from blind_transport import Route,Team
        from types import SimpleNamespace
        mission=SimpleNamespace(duration=1.,motion_duration=1.,sample=lambda t:(np.zeros(3),))
        team=Team(Route(mission,1.),self.p,self.vehicles,spec('标量风廊').case_config['未知扰动控制'])
        team.steer[:]=[10.,0.,0.]
        team.obs.extra[:]=[120.,0.,0.]
        for mode in ['测力无效','未同步或过期','窗口积累']:
            team.obs.status=mode
            prev=team.steer.copy()
            team.mu(0.)
            np.testing.assert_allclose(team.steer,prev*np.exp(-.01/team.filter_time))
        team.obs.status='有效'
        team.mu(0.)
        self.assertGreater(team.steer[0],10.)

    def test_no_unreported_fault_on_cartesian_control(self):
        from three_axis_proxy import CartesianProxy
        with self.assertRaises(ValueError):
            CartesianProxy(dict(self.cfg,丢包区间=[[1,.2,.4]]))

    def test_regression_ablation_disables_prediction_only(self):
        from blind_transport import Route,Team
        from types import SimpleNamespace
        mission=SimpleNamespace(duration=1.,motion_duration=1.,sample=lambda t:(np.zeros(3),))
        def observer(case):
            return Team(Route(mission,1.),self.p,self.vehicles,spec(case).case_config['未知扰动控制']).obs
        a,b=observer('回归风廊'),observer('纯回归风廊')
        for k in range(65):
            t=k*.01
            self.x[0,3]=1.5*t*t
            packet=TensionPacket(t,t+.04,np.full(3,147.15),[True]*3)
            for o in (a,b):
                o.observe(t+.04,t,self.x,packet)
            if k>=20:
                np.testing.assert_equal(a.raw,b.raw)
                np.testing.assert_equal(a.drag,b.drag)
                np.testing.assert_equal(b.lead,0.)
        self.assertGreater(a.lead[0],1.)
        self.assertGreater(a.extra[0],b.extra[0])

    def test_new_is_only_observer(self):
        a=spec('标量风廊').case_config
        b=spec('回归风廊').case_config
        b['未知扰动控制'].pop('冲量回归外推')
        b['未知扰动控制']['版本']=3
        self.assertEqual(a,b)
