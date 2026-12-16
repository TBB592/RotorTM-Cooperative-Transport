import unittest
from pathlib import Path
import sys
import numpy as np
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
from equilibrium import EquilibriumTeam,feasible_gain
from blind_transport import Route
from margin_trials import spec,ROOT
from mountain_profile import independent_parameters


class EquilibriumTest(unittest.TestCase):
    def make(self,case='开发1'):
        cfg=spec(case).case_config
        p,u=independent_parameters(ROOT/'参数设置'/cfg['重载基准'])
        m=SimpleNamespace(duration=1.,motion_duration=1.,sample=lambda t:(np.zeros(3),))
        team=EquilibriumTeam(Route(m,1.),p,u,dict(cfg['未知扰动控制'],平衡分配=[.8,.28,50.,.8]))
        team.obs.extra=np.array([0.,100.,0.])
        team.obs.status='有效'
        return team

    def test_interval(self):
        rng=np.random.default_rng(20261215)
        for _ in range(500):
            f=rng.normal(size=(3,3))*50
            s=rng.normal(size=(3,3))*50
            cap=np.linalg.norm(f,axis=1)+rng.uniform(1,200,size=3)
            k=feasible_gain(f,s,cap)
            self.assertGreater(k,0)
            self.assertLessEqual(np.max(np.linalg.norm(f+k*s,axis=1)-cap),1.e-8)
            self.assertGreater(np.max(np.linalg.norm(f+(k+1.e-6)*s,axis=1)-cap),0)
        self.assertEqual(feasible_gain(f,s,np.zeros(3)),0.)

    def test_no_prior_and_drop(self):
        t=self.make()
        hover=t.static.copy()
        t.mu(0.)
        self.assertEqual(t.bias,0.)
        for i in range(1,401):
            t.mu(i*.01)
        self.assertGreater(t.bias,.75)
        self.assertLess(np.max(abs(np.array(t.internal_rows)[:,10:16])),1.e-9)
        np.testing.assert_equal(t.static,hover)
        t.obs.status='测力无效'
        before=t.bias
        t.mu(4.01)
        self.assertLess(t.bias,before)
        self.assertEqual(t.internal_rows[-1][16],0.)

    def test_denied_plant_information(self):
        t=self.make()
        for case in ('第1机85','测力延迟','二绳失效'):
            q=self.make(case)
            np.testing.assert_array_equal(t.cap,q.cap)
            np.testing.assert_array_equal(t.S,q.S)
            self.assertFalse(hasattr(q,'wind_seed'))
            self.assertFalse(hasattr(q,'case_config'))

    def test_calm(self):
        t=self.make()
        t.obs.extra.fill(0.)
        for i in range(10):
            np.testing.assert_allclose(t.mu(.01*i),t.static,atol=1e-10)
        self.assertEqual(t.bias,0.)
