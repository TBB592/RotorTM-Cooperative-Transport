"""E17 deterministic component tests. No simulator-side wind or slot inputs."""
import unittest
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
import horizontal_prediction as law
from horizontal_team import options


class HorizontalTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rho=np.array([[1.4,0.,.5],[-.7,1.212435565,.5],[-.7,-1.212435565,.5]])
        cls.K,cls.plane=law.gains(options('joint'),cls.rho)

    def setUp(self):
        self.x=np.zeros((4,3))
        self.x[1:]=self.rho+[0.,0.,5.]
        self.x[1:,:2]*=2.2
        self.v=np.zeros((8,3))
        self.rot=np.repeat(np.eye(3)[None],4,axis=0)
        self.ref=np.zeros(9)
        self.mem=law.initial(self.rho)
        self.meas=np.full(3,156.)

    def step(self,mode='joint'):
        return law.core(self.x,self.v,self.rot,self.rho,self.meas,self.ref,self.mem,
                        self.K,self.plane,np.array(options(mode)),792.1)

    def test_translation_and_input_contract(self):
        import inspect
        self.assertEqual(list(inspect.signature(law.core.py_func).parameters),
                         'x v R rho meas ref mem K plane opts cap'.split())
        a=self.step()
        self.mem=law.initial(self.rho)
        self.x+=[200.,-12.,30.]
        self.ref[:3]=[200.,-12.,30.]
        for left,right in zip(a,self.step()):
            np.testing.assert_allclose(left,right,atol=1.e-9)

    def test_budget_and_slew_including_start(self):
        rng=np.random.default_rng(6100)
        for _ in range(350):
            self.ref[2]=rng.uniform(-.4,.4)
            self.v[:4]=rng.normal(0.,.6,(4,3))
            self.meas=rng.uniform(110.,220.,3)
            a=rng.uniform(-.30,.30,3)
            self.rot[1:,0,0]=self.rot[1:,2,2]=np.cos(a)
            self.rot[1:,0,2]=np.sin(a)
            self.rot[1:,2,0]=-np.sin(a)
            prev=self.mem.copy()
            U,F,_,common,gap,_=self.step()
            self.assertTrue(np.all((U>0.)&(U<=792.100000001)))
            self.assertAlmostEqual(U@self.rot[1:,2,2],3*common+min(gap,0.),places=7)
            self.assertLessEqual(np.linalg.norm(self.mem[39,:2]),305.000001)
            self.assertLessEqual(np.linalg.norm(self.mem[40]-prev[40]),.600001)
            self.assertLessEqual(np.linalg.norm(F[:,:2]-prev[3:6,:2],axis=1).max(),4.100001)

    def test_projected_line_and_common_error(self):
        self.v[1,1]=.6
        _,_,goal,*_=self.step()
        lines=self.x[1:]-self.rho
        q=lines/np.linalg.norm(lines,axis=1)[:,None]
        q[0,1]+=.18*.6/5.
        q/=np.linalg.norm(q,axis=1)[:,None]
        residual=goal[:,:2]-q[:,:2]*.09*156.
        np.testing.assert_allclose(self.mem[46:49,:2],residual)
        np.testing.assert_allclose(self.mem[41,:2],residual.mean(axis=0))

    def test_ablations_are_local_and_affect_control(self):
        self.mem[32,0]=60.
        self.mem[34:36,1]=7.
        state=self.mem.copy()
        joint=self.step()
        for mode,indices in [('noPrediction',[30,37,38,39,40]),('noTension',[31,33])]:
            np.testing.assert_array_equal(np.flatnonzero(np.subtract(options('joint'),options(mode))),indices)
            self.mem=state.copy()
            result=self.step(mode)
            self.assertGreater(np.linalg.norm(result[1]-joint[1]),1.e-6)
        self.mem=state.copy()
        self.meas[0]+=10.
        changed=self.step()
        self.assertGreater(np.linalg.norm(joint[0]-changed[0]),1.e-6)


class ShadowForecastTests(unittest.TestCase):
    def test_delay_and_exact_reconstruction(self):
        from impulse_forecast import ImpulseForecast
        predictor=ImpulseForecast(10)
        a=np.zeros(2)
        b=np.zeros(2)
        f=np.zeros(2)
        g=np.zeros(2)
        h=np.zeros(2)
        for j,u in enumerate(np.random.default_rng(6100).normal(0.,95.,(500,2))):
            a+=.027*(u-a)
            b+=.027*(a-b)
            f+=.115*(u-f)
            g+=.115*(f-g)
            h+=.035*(g-h)
            base,lead,learned=predictor.step(b.copy())
            np.testing.assert_allclose(lead,g+.24*(g-h),atol=1.e-8)
            np.testing.assert_allclose(base,g,atol=1.e-8)
            if j<19:
                np.testing.assert_array_equal(learned,base)
            self.assertLessEqual(np.linalg.norm(learned-base),65.000001)


if __name__=='__main__':
    unittest.main()
