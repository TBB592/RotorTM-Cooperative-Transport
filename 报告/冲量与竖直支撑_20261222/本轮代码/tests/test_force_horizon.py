"""E18. Test inputs are delayed packet equivalents, no ground truth."""
import sys
from pathlib import Path
import numpy as np
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
from horizon_team import options
import impulse_support as controller
import horizontal_prediction as e17
from force_horizon import plan


class HorizonTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rho=np.array([[1.4,0.,.5],[-.7,1.212435565,.5],[-.7,-1.212435565,.5]])
        cls.K,cls.plane=controller.gains(options('joint'),cls.rho)

    def setUp(self):
        self.x=np.zeros((4,3))
        self.x[1:]=self.rho+[0.,0.,5.]
        self.x[1:,:2]*=2.2
        self.v=np.zeros((8,3))
        self.R=np.repeat(np.eye(3)[None],4,axis=0)
        self.ref=np.zeros(9)
        self.mem=controller.initial(self.rho)
        self.meas=np.full(3,156.)
        self.cap=792.1

    def tick(self,mode='joint',mem=None):
        return controller.core(self.x,self.v,self.R,self.rho,self.meas,self.ref,
            self.mem if mem is None else mem,self.K,self.plane,np.array(options(mode)),self.cap)

    def test_baseline_cycle_equivalence(self):
        old=e17.initial(self.rho)
        rng=np.random.default_rng(6100)
        for i in range(150):
            self.meas=rng.uniform(120.,180.,3)
            self.v[:4]=rng.normal(0.,.2,(4,3))
            self.v[0,0]+=i*.018
            expected=e17.core(self.x,self.v,self.R,self.rho,self.meas,self.ref,old,
                              self.K,self.plane,np.array(e17.OPTIONS),self.cap)
            for a,b in zip(expected,self.tick('baseline')):
                np.testing.assert_allclose(a,b,atol=1.e-8)
            np.testing.assert_allclose(self.mem[:55],old,atol=1.e-8)

    def test_caps_slew_and_translation(self):
        rng=np.random.default_rng(6101)
        peak=0.
        for i in range(300):
            self.meas=rng.uniform(100.,215.,3)
            self.v[:4]=rng.normal(0.,.35,(4,3))
            self.v[0,1]+=i*.02
            self.ref[2]=rng.uniform(-.25,.25)
            ang=rng.uniform(-.3,.3,3)
            self.R[1:,0,0]=self.R[1:,2,2]=np.cos(ang)
            self.R[1:,0,2]=np.sin(ang)
            self.R[1:,2,0]=-np.sin(ang)
            before=self.mem.copy()
            U,F,goal,z,gap,_=self.tick()
            peak=max(peak,self.mem[62,0])
            self.assertTrue(np.all((U>0.)&(U<=self.cap+1.e-9)))
            self.assertAlmostEqual(U@self.R[1:,2,2],3*z+min(0.,gap),places=7)
            self.assertLessEqual(np.linalg.norm(self.mem[58,:2]),90.000001)
            self.assertLessEqual(np.linalg.norm(F[:,:2]-before[3:6,:2],axis=1).max(),4.100001)
            self.assertLessEqual(np.linalg.norm(self.mem[40]-before[40]),.600001)
            if i==210:
                shift=[205.,15.,24.]
                self.x+=shift
                self.ref[:3]+=shift
                test=self.tick(mem=before)
                for a,b in zip((U,F,goal),test[:3]):
                    np.testing.assert_allclose(a,b,atol=1.e-8)
                self.x-=shift
                self.ref[:3]-=shift
        self.assertGreater(peak,.5)

    def test_nominal_drag_not_a_gust(self):
        self.v[:4,0]=4.
        self.ref[3]=4.
        self.mem[0]=self.v[0]
        # Only inspect the switch. Provide a fixed synthetic input with
        # matched motion drag and slow observer average.
        self.mem[1:3,0]=self.mem[60:62,0]=-.643125*3*4**2
        self.tick()
        self.assertEqual(self.mem[62,0],0.)

    def test_finite_horizon_gradient_against_forward_rollout(self):
        p=np.array(options('joint'))
        self.v[0,:2]=[.6,-.3]
        self.x[0,:2]=[.12,.08]
        self.mem[39,:2]=[120.,30.]
        self.mem[40,:2]=[70.,0.]
        self.mem[32,:2]=[70.,0.]
        self.mem[28]=790.
        q=np.array([[.3,0.,.953939],[-.3,0.,.953939],[0.,0.,1.]])
        plan(self.x,self.v,self.R,q,self.meas,self.ref,self.mem,np.zeros((3,3)),
             np.zeros(2),self.cap,p,1.)
        def cost(c):
            e,w,u,t=.12,.6,0.,0.
            total=1.e-6*c*c
            for j in range(15):
                tau=.1*(j+.5)
                thrust=(1.-(1.+7.*tau)*np.exp(-7.*tau))*c
                air=70.+.5**j*(120.+30.*.6-70.)
                aw=(t+air-30*w)/45.
                au=(3*thrust-t+.18*70.)/195.
                e+=.1*w+.005*aw
                t+=9.*(u-w)+.45*(au-aw)
                w+=.1*aw
                u+=.1*au
                total+=e**2+p[47]*w*w+.04*u*u+p[48]*(t+air)**2
            return total
        v=self.mem[57,0]
        self.assertAlmostEqual(cost(v-.1),cost(v+.1),places=8)
        self.assertLess(cost(v),cost(v+1.))

    def test_reserve_and_pulse_change_requests(self):
        self.mem[1:3,0]=self.mem[32,0]=120.
        self.mem[34:36,0]=40.
        self.mem[40,0]=120.
        self.mem[62,0]=1.
        self.x[0,2]=-.35
        self.ref[5]=.4
        self.v[0,0]=.25
        self.v[0,2]=.15
        self.mem[0]=self.v[0]
        self.mem[55,0]=-.22
        test={}
        for name in ('joint','noPlan','noReserve','noPulse'):
            m=self.mem.copy()
            self.tick(name,m)
            test[name]=m
        self.assertGreater(test['joint'][58,2],0.)
        self.assertEqual(test['noReserve'][58,2],0.)
        self.assertLess(test['joint'][9,1],test['noReserve'][9,1])
        self.assertGreater(np.linalg.norm(test['joint'][57]-test['noPlan'][57]),.01)
        self.assertGreater(np.linalg.norm(test['joint'][63]-test['noPulse'][63]),.01)


if __name__=='__main__':unittest.main()
