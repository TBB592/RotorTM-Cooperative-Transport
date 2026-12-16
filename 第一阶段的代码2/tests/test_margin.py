"""Opt-in E9 and single-factor design regression tests."""
import unittest
import sys
from pathlib import Path
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
from reserve_tracking import reserve_project
from margin_trials import spec, POWER, SENSORS, DEV, UNSEEN
from reserve_trials import spec as previous
import test_reserve_tracking


class AllocationTests(unittest.TestCase):
    def test_kkt(self):
        rng=np.random.default_rng(128)
        for weight in (0.,.25,2.,20.):
            for _ in range(250):
                z=rng.uniform(.86,1.,3)
                r=rng.uniform(700.,980.,3)
                cap=rng.uniform(790.,890.,3)
                f=reserve_project(r,z,cap,weight)
                self.assertTrue(np.all((f>=0)&(f<=cap)))
                g=f-r+weight*z*(z@(f-r))
                self.assertTrue(np.all(np.abs(g[f<cap])<1e-8))
                self.assertTrue(np.all(g[f==cap]<=1e-8))

    def test_free_upper_newly_active(self):
        cap=np.full(3,880.)
        r=np.array([923.,879.,790.])
        z=np.ones(3)
        f=reserve_project(r,z,cap,20.)
        np.testing.assert_allclose(f,[880.,880.,830.])
        self.assertLess(abs(z@(f-r)),abs(z@(np.minimum(r,cap)-r)))
        self.assertRaises(RuntimeError,reserve_project,-r,z,cap,20.)

    def test_end_to_end(self):
        fixture=test_reserve_tracking.ReserveTests()
        fixture.setUp()
        r=fixture.r
        r.headroom=.055
        r.support=20.
        base=np.array([926.,821.,795.])
        r.obs.extra.fill(0.)
        f=r.apply(base)
        self.assertTrue(np.all(f<=.945*r.limits+1e-9))
        self.assertTrue(np.all(f[1:]>base[1:]))
        np.testing.assert_allclose(f,r.allocation[-1][4:7])
        r.obs.status='测力无效'
        for _ in range(50):
            f=r.apply(base)
        np.testing.assert_allclose(f,np.minimum(base,.945*r.limits))
        r.obs.status='有效'
        r.obs.tension[:]=.6
        self.assertRaisesRegex(RuntimeError,'预计张力',r.apply,base)

    def test_single_factor(self):
        base=spec('开发1').case_config
        old=previous('复验1').case_config
        prior=old.pop('未知扰动控制')
        self.assertNotIn('预留比例',prior['余量控制'])
        self.assertEqual(old,{k:v for k,v in base.items() if k!='未知扰动控制'})
        for name in POWER:
            job=spec(name)
            self.assertEqual((job.seed,job.wind_seed),(6100,7241))
            ratios=job.case_config['执行器'].pop('可用推力比例')
            i,p=POWER[name]
            self.assertEqual(ratios,[p if k==i else 1. for k in (1,2,3)])
            job.case_config['执行器']['可用推力比例']=[1.]*3
            self.assertEqual(job.case_config,base)
        for name in SENSORS:
            cfg=spec(name).case_config
            cfg['标量测力']=base['标量测力']
            self.assertEqual(cfg,base)
        for name in (*DEV,*UNSEEN):
            self.assertEqual(spec(name).case_config,base)
        self.assertEqual(len({spec(k).wind_seed for k in (*DEV,*UNSEEN)}),10)
