"""Bench checks with synthetic inputs. No ROS or simulator truths in estimator."""
import sys
import unittest
from pathlib import Path
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
from mountain_profile import independent_parameters
from independent_trial import spec,ROOT,groups,moment,physical
from independent_tension import ImpulseObserver,CellFilter,slope
from axial_cells import DiagnosedPacket


class ImpulseTests(unittest.TestCase):
    def setUp(self):
        cfg=spec(3).case_config
        p,u=independent_parameters(ROOT/'参数设置'/cfg['重载基准'])
        self.o=ImpulseObserver(p,cfg['未知扰动控制'])
        self.hover=np.full(3,80.*9.81)
        self.o.configure(np.array([a.mass for a in u]),self.hover)
        self.state=np.zeros((4,13))
        self.state[:,6]=1.
        self.state[1:,:3]=self.o.rho+[0,0,5.]

    def feed(self,k,missing=(),value=99999.,reason='通道失效',lag=4):
        ok=np.ones(3,bool)
        ok[list(missing)]=False
        clock=k*.01
        stamp=max(0,k-4)*.01
        p=None
        if k>=lag:
            p=DiagnosedPacket((k-lag)*.01,clock,np.where(ok,147.15,value),ok,
                              tuple('正常' if flag else reason for flag in ok))
        self.o.observe(clock,stamp,self.state.ravel(),p)
        self.o.command(clock,self.hover)

    def test_hover_and_visible_outage(self):
        for k in range(66):self.feed(k)
        for k in range(66,92):
            self.feed(k,[1])
            self.assertAlmostEqual(self.o.tension[1],147.15,places=7)
            self.assertFalse(self.o.valid[1])
            self.assertEqual(self.o.difference[1],0.)
            self.assertTrue(self.o.partial)
        self.feed(92)
        self.assertTrue(self.o.valid.all())
        self.assertEqual(self.o.difference[1],0.)

    def test_reject_missing_history_and_multi_channel(self):
        for k in range(32):self.feed(k)
        self.feed(32,[1])
        self.assertFalse(self.o.partial)
        for k in range(33,96):self.feed(k)
        del self.o.forces[65]
        self.feed(96,[1])
        self.assertEqual(self.o.previous_missing,-1)
        self.feed(97,[0,1])
        self.assertEqual(self.o.previous_missing,-1)
        self.feed(98,[2],reason='无载或超量程')
        self.assertEqual(self.o.previous_missing,-1)

    def test_source_aligned_no_future(self):
        for k in range(80):self.feed(k,lag=12)
        self.state[0,10:13]=500
        self.state[2,6:10]=[0,1,0,0]
        self.o.forces[78][1]=0.
        self.feed(80,[1],lag=12)
        self.assertAlmostEqual(self.o.tension[1],147.15,places=6)

    def test_unknown_torque_signal(self):
        # H slope exactly aligned with the lost line. The aircraft impulse is
        # unchanged. Test the local equations separately from flight stability.
        axis=np.cross(self.o.rho[1],[0.,0.,1.])
        torque=axis*10/np.linalg.norm(axis)
        for k in range(90):
            self.state[0,10:13]=np.linalg.solve(self.o.I,torque*(k-89)*.01)
            self.feed(k,[1] if k>=85 else [])
        self.assertTrue(self.o.partial)
        self.assertLess(abs(self.o.tension[1]-147.15),3.)
        self.assertGreater(abs(self.o.diag[-1][3]-147.15),6.)

    def test_filter_rejects_dropouts_and_tracks_ramp(self):
        f=CellFilter()
        rng=np.random.default_rng(6199)
        for k in range(220):
            sample=DiagnosedPacket(k*.01,k*.01+.04,150+rng.normal(0,2,3),np.ones(3,bool),('正常',)*3)
            f.update(sample)
        self.assertTrue(f.high)
        for k in range(220,230):
            sample=DiagnosedPacket(k*.01,k*.01+.04,np.full(3,100+k*.5),np.ones(3,bool),('正常',)*3)
            result=f.update(sample)
        np.testing.assert_allclose(result.tension,sample.tension)
        drop=DiagnosedPacket(2.30,2.34,[100,np.nan,140],[True,False,True],('正常','丢包','正常'))
        self.assertIs(f.update(drop),drop)
        self.assertFalse(len(f.values))

    def test_plant_and_controller_split(self):
        jobs=[spec(k) for k in (10,11,12,13)]
        for j,job in enumerate(jobs):
            self.assertEqual(job.case_config['未知扰动控制'],jobs[0].case_config['未知扰动控制'])
            limit=job.case_config['执行器']['可用推力比例']
            if j:self.assertEqual(limit[j-1],.85)
        self.assertEqual(spec(8).case_config,spec(3).case_config)
        self.assertEqual(spec(14).case_config,spec(3).case_config)
        self.assertEqual(spec(9).case_config,spec(6).case_config)

    def test_physical_torque(self):
        from types import SimpleNamespace
        def native(self,*args):
            self.moment=np.zeros(3)
            return np.ones(3),np.ones(3),np.zeros((3,3))
        for strength in (10.,-10.,15.):
            for t in (124.,125.,126.,127.,128.):
                m=moment(t,strength)
                self.assertAlmostEqual(np.linalg.norm(m),abs(strength) if 125<=t<=127 else 0.)
                f,tau,air=physical(native,strength)(SimpleNamespace(),None,t,None,None)
                np.testing.assert_allclose(tau-1,m)
                np.testing.assert_allclose(f,1.)
                np.testing.assert_allclose(air,0.)
    def test_impulse_normalization(self):
        b,w=slope(41)
        self.assertAlmostEqual(w.sum(),1.)
        self.assertAlmostEqual(b.sum(),0.)
        self.assertAlmostEqual(b@(.01*np.arange(41)),1.)
