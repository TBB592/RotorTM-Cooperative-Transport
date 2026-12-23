"""Candidate E16. Controller-only tests with no air field or degradation flags."""
import sys
import unittest
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import project_paths
import impulse_budget as law
from impulse_budget_team import options


class ImpulseBudgetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rho=np.array([[1.4,0.,.5],[-.7,1.212435565,.5],[-.7,-1.212435565,.5]])
        cls.K,cls.plane=law.gains(options('coupled'),cls.rho)

    def setUp(self):
        self.x=np.zeros((4,3))
        self.x[1:]=self.rho+[0.,0.,5.]
        self.x[1:,:2]*=2.2
        self.v=np.zeros((8,3))
        self.rot=np.repeat(np.eye(3)[None],4,axis=0)
        self.ref=np.zeros(9)
        self.mem=law.initial(self.rho)
        self.meas=np.full(3,156.)

    def command(self,mode='coupled'):
        return law.core(self.x,self.v,self.rot,self.rho,self.meas,self.ref,self.mem,
                        self.K,self.plane,np.array(options(mode)),792.1)

    def test_total_support_at_random_attitudes(self):
        rng=np.random.default_rng(6100)
        for _ in range(400):
            a=rng.uniform(-.2,.2,3)
            self.rot[1:,0,0]=self.rot[1:,2,2]=np.cos(a)
            self.rot[1:,0,2]=np.sin(a)
            self.rot[1:,2,0]=-np.sin(a)
            self.v[4]=rng.normal(0,.2,3)
            self.ref[2]=rng.uniform(-.3,.3)
            U,_,_,common,gap,_=self.command()
            self.assertAlmostEqual(U@self.rot[1:,2,2],3*common+min(gap,0.),places=7)
            self.assertTrue(np.all((U>=0)&(U<=792.100000001)))
            self.assertTrue(.22<=self.mem[9,1]<=1.00001)

    def test_closing_speed_predicts_risk_without_contact(self):
        self.v[2,1]=-.55
        self.v[3,1]=.55
        self.mem[31,1]=5.1
        initial=self.mem.copy()
        for _ in range(40):self.command()
        closing=self.mem[31,1]
        self.mem=initial
        self.v[2:4]*=-1
        for _ in range(40):self.command()
        self.assertLess(closing,self.mem[31,1])
        self.assertGreater(np.linalg.norm(self.x[2]-self.x[3]),4.5)

    def test_common_momentum_rejects_internal_vertical_motion(self):
        self.mem[1:3,1]=110.
        self.mem[32,1]=110.
        self.v[0,2]=.22
        self.v[1:4,2]=-.22*45/195
        self.mem[0]=self.v[0]
        initial=self.mem.copy()
        corrected=self.command()
        self.assertAlmostEqual(self.mem[33,0],0.)
        self.mem=initial
        baseline=self.command('payload')
        self.assertGreater(corrected[3],baseline[3])
        self.assertGreater(sum(corrected[0]),sum(baseline[0]))

    def test_translation_invariance_and_no_route_position_trigger(self):
        initial=self.mem.copy()
        a=self.command()
        self.mem=initial
        shift=np.array([209.,2.,28.])
        self.x+=shift
        self.ref[:3]+=shift
        b=self.command()
        for first,second in zip(a,b):
            np.testing.assert_allclose(first,second,atol=1.e-8)

    def test_no_wind_clock_for_constant_ablation(self):
        self.ref[5]=.6
        self.mem[32,1]=120.
        self.mem[1:3,1]=120.
        self.command('constant')
        self.assertEqual(self.mem[9,1],1.)

    def test_observed_tension_changes_actuation(self):
        initial=self.mem.copy()
        a=self.command()
        self.mem=initial
        self.meas[2]+=12.
        b=self.command()
        self.assertGreater(np.max(abs(a[0]-b[0])),1.e-4)

    def test_spatial_ablation_is_local(self):
        self.mem[30,1]=10.
        initial=self.mem.copy()
        a=self.command()
        self.mem=initial
        b=self.command('noSpatial')
        self.assertGreater(a[-1],b[-1])
        np.testing.assert_array_equal(np.flatnonzero(np.subtract(options('coupled'),options('noSpatial'))),[18])

if __name__=='__main__':unittest.main()
