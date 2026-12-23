import sys
import unittest
from pathlib import Path
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
from axial_cells import DiagnosedPacket
from mountain_profile import independent_parameters
from robust_trial import ROOT,groups,spec,checked_profile
from window_tension import WindowObserver
from partial_tension import PartialObserver


class WindowTests(unittest.TestCase):
    def setUp(self):
        cfg=spec(1).case_config
        self.p,_=independent_parameters(ROOT/'参数设置'/cfg['重载基准'])
        self.settings=cfg['未知扰动控制']
        self.o=WindowObserver(self.p,self.settings)
        self.x=np.zeros((4,13))
        self.x[:,6]=1.
        self.x[1:,:3]=self.o.rho+[0,0,5.]

    def feed(self,k,missing=(),o=None,lag=4,late=0.,reason='通道失效'):
        o=o or self.o
        ok=np.ones(3,bool)
        ok[list(missing)]=False
        t=k*.01
        # A deliberately extreme value in an invalid channel must have no effect.
        packet=DiagnosedPacket(t,t+lag*.01+late,np.where(ok,147.15,99999.),ok,
                                tuple('正常' if x else reason for x in ok))
        o.observe(t+lag*.01,t+(lag-4)*.01,self.x.ravel(),packet)

    def test_current_sensors_and_recovery(self):
        for k in range(25):self.feed(k)
        for k in range(25,65):
            self.feed(k,[1])
            self.assertTrue(self.o.partial)
            self.assertAlmostEqual(self.o.tension[1],147.15)
            self.assertFalse(self.o.valid[1])
            self.assertEqual(self.o.difference[1],0.)
        for k in range(65,90):self.feed(k)
        self.assertFalse(self.o.partial)
        self.assertTrue(self.o.valid.all())

    def test_no_future_or_gap(self):
        for k in range(31):self.feed(k,lag=12)
        # New pose is eight samples ahead of load cell. Use only earlier poses.
        self.x[0,10:13]=100.
        self.feed(31,[1],lag=12)
        self.assertAlmostEqual(self.o.tension[1],147.15)
        del self.o.buffer[22]
        self.feed(32,[1],lag=12)
        self.assertFalse(self.o.partial)

    def test_rejections(self):
        for k in range(24):self.feed(k)
        self.feed(24,[0,1])
        self.assertFalse(self.o.partial)
        self.feed(25,[1],reason='无载或超量程')
        self.assertFalse(self.o.partial)
        self.feed(26,[1],late=.01)
        self.assertFalse(self.o.valid.any())
        self.feed(27,[1])
        self.assertEqual(self.o.previous_missing,-1)

    def test_known_momentum_slope(self):
        a=np.cross(self.o.rho[1],[0,0,1.])
        for k in range(25):
            self.x[0,10:13]=np.linalg.solve(self.o.I,8*a*k*.01)
            self.feed(k,[1] if k==24 else [])
        self.assertAlmostEqual(self.o.tension[1],155.15)
        # An unrelated cross-axis torque must trigger the residual guard.
        for k in range(25,50):
            self.x[0,10:13]=np.linalg.solve(self.o.I,[0.,0.,30*k*.01])
            self.feed(k,[1])
        self.assertEqual(self.o.previous_missing,-1)

    def test_noisy_hover(self):
        rng=np.random.default_rng(6100)
        old=PartialObserver(self.p,self.settings)
        for k in range(225):
            self.x[0,10:13]=rng.normal(0,.01,3)
            for o in [old,self.o]:self.feed(k,[1] if k>=25 else [],o)
        before,after=[np.array(o.entries)[25:,2:4] for o in (old,self.o)]
        self.assertGreater((after[:,0]==2).sum(),190)
        self.assertLess((before[:,0]==2).sum(),20)
        self.assertLess(np.sqrt(np.nanmean((after[:,1]-147.15)**2)),3.)

    def test_paired_settings(self):
        for i in range(0,len(groups),2):
            pair=[spec(i+j) for j in range(2)]
            self.assertEqual(pair[0].wind_seed,pair[1].wind_seed)
            self.assertEqual(pair[0].seed,pair[1].seed)
            for job in pair:
                blind=job.case_config['未知扰动控制']
                blind.pop('版本')
                blind['单绳容错'].pop('角动量样本数',None)
            self.assertEqual(pair[0].case_config,pair[1].case_config)

    def test_no_other_plant_changes(self):
        cfg=spec(3).case_config
        cfg['真实对象']['质量比例']=1.1
        with self.assertRaises(ValueError):
            checked_profile(None)(cfg,None,None,None,None,None,None,None)


from matched_tension import MatchedObserver
from matched_trial import spec as matched_spec


class MatchedTests(WindowTests):
    def setUp(self):
        super().setUp()
        self.o=MatchedObserver(self.p,self.settings)

    def test_trapezoid_and_dynamic_balance(self):
        np.testing.assert_allclose(self.o.weights_m.sum(),1.,rtol=0.,atol=1.e-12)
        a=np.cross(self.o.rho,[0.,0.,1.])
        H=np.zeros(3)
        # Nonstationary known channels. Construct an exact discrete impulse balance.
        for k in range(45):
            force=np.array([135.+1.5*k,0.,172.-1.4*k])
            force[1]=8.-(force@a)@a[1]/(a[1]@a[1])
            torque=force@a
            if k:H+=.005*(prev+torque)
            prev=torque
            self.x[0,10:13]=np.linalg.solve(self.o.I,H)
            t=k*.01
            packet=DiagnosedPacket(t,t+.04,force,[True,k<24,True],('正常','通道失效','正常'))
            self.o.observe(t+.04,t,self.x.ravel(),packet)
            if k>=24:
                self.assertAlmostEqual(self.o.tension[1],force[1],places=8)
                self.assertLess(self.o.entries[-1][4],1.e-8)

    def test_other_line_dropped_in_window(self):
        for k in range(25):self.feed(k)
        self.feed(25,[0])
        self.feed(26,[1])
        self.assertEqual(self.o.previous_missing,-1)
        for k in range(27,48):self.feed(k,[1])
        self.assertEqual(self.o.previous_missing,1)

    def test_same_parameters_as_window(self):
        for k in range(5):
            old,new=spec(2*k+1),matched_spec(k)
            self.assertEqual((old.seed,old.wind_seed),(new.seed,new.wind_seed))
            old.case_config['未知扰动控制']['版本']=13
            self.assertEqual(old.case_config,new.case_config)
