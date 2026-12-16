import unittest
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
import numpy as np
from axial_cells import DiagnosedPacket
from partial_tension import PartialObserver,reconstruct
from mountain_profile import independent_parameters
from partial_trial import spec,ROOT


class FaultTests(unittest.TestCase):
    def setUp(self):
        cfg=spec(1).case_config
        p,_=independent_parameters(ROOT/'参数设置'/cfg['重载基准'])
        self.o=PartialObserver(p,cfg['未知扰动控制'])
        self.x=np.zeros((4,13))
        self.x[:,6]=1.
        self.x[1:,:3]=self.o.rho+[0,0,5.]
    def feed(self,k,missing=(),late=0.,reason='通道失效'):
        ok=np.ones(3,bool)
        ok[list(missing)]=False
        y=np.where(ok,147.15,np.nan)
        t=k*.01
        p=DiagnosedPacket(t,t+.04+late,y,ok,tuple('正常' if b else reason for b in ok))
        self.o.observe(t+.04,t,self.x.ravel(),p)
    def test_projection(self):
        rng=np.random.default_rng(11)
        for _ in range(100):
            q=rng.normal(0,.08,(3,3))+[0,0,1]
            q/=np.linalg.norm(q,axis=1,keepdims=True)
            f=rng.uniform(50.,250.,3)
            tau=f@np.cross(self.o.rho,q)
            for i in range(3):
                y=f.copy()
                y[i]=np.nan
                v,r=reconstruct(q,self.o.rho,tau,y,i,12.)
                self.assertAlmostEqual(v,f[i])
                self.assertLess(r,1.e-8)
    def test_recovery_and_fresh_measurements(self):
        for k in range(25):self.feed(k)
        for k in range(25,34):
            self.feed(k,[1])
            self.assertTrue(self.o.partial)
            self.assertFalse(self.o.valid[1])
            self.assertAlmostEqual(self.o.tension[1],147.15)
        for k in range(34,56):self.feed(k)
        self.assertFalse(self.o.partial)
        self.assertTrue(self.o.valid.all())
    def test_refuse_bad_input(self):
        for k in range(25):self.feed(k)
        self.feed(25,[0,2])
        self.assertEqual(self.o.previous_missing,-1)
        self.feed(26,[0],reason='无载或超量程')
        self.assertEqual(self.o.previous_missing,-1)
        self.feed(27,[0],late=.01)
        self.assertEqual(self.o.previous_missing,-1)
        self.assertFalse(self.o.partial)
        self.assertFalse(self.o.valid.any())
        self.feed(29,[0])
        self.assertEqual(self.o.previous_missing,-1)
    def test_degenerate_line_or_unexplained_torque(self):
        q=np.tile([0.,0.,1.],(3,1))
        f=np.array([np.nan,147.15,147.15])
        for arms,tau in [(q,np.zeros(3)),(self.o.rho,np.array([0.,0.,20.]))]:
            self.assertTrue(np.isnan(reconstruct(q,arms,tau,f,0,12.)[0]))
