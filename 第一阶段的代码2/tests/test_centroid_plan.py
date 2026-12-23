"""Independent checks on the E19 horizontal predictor and E18 fallback."""
import sys
from pathlib import Path
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
import centroid_support as law
import impulse_support as previous
from centroid_team import options
from centroid_plan import axis_solution
from horizon_team import options as old_options


class GeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rho=np.array([[1.4,0.,.5],[-.7,1.212435565,.5],[-.7,-1.212435565,.5]])
        cls.K,cls.plane=law.gains(options('joint'),cls.rho)

    def setUp(self):
        self.x=np.zeros((4,3))
        self.x[1:]=self.rho+[0.,0.,5.]
        self.x[1:,:2]*=2.2
        self.v=np.zeros((8,3))
        self.R=np.repeat(np.eye(3)[None],4,axis=0)
        self.ref=np.zeros(9)
        self.mem=law.initial(self.rho)
        self.meas=np.full(3,156.)
        self.cap=792.1

    def tick(self,mode='joint',mem=None):
        return law.core(self.x,self.v,self.R,self.rho,self.meas,self.ref,
            self.mem if mem is None else mem,self.K,self.plane,np.array(options(mode)),self.cap)

    def test_independent_rollout_and_optimum(self):
        p=np.array(options('joint'))
        c,ec,rp,de,dr=axis_solution(.3,-.1,.35,.28,.1,-.4,40.,14.,23.,.3,23.,18.,-25.,97.,-.2,p)

        def cost(command):
            cm,vc,r,w=.3,-.1,.35,.28
            total=1.e-6*command**2
            for i in range(int(p[45])):
                t=i*.1
                dm=-.4*p[59]*np.sin(3.*t)*np.exp(-1.3*t)/3.
                lag=np.exp(-7.*(t+.05))
                H=command+((14-command)*(1+7*(t+.05))+23.*(t+.05))*lag
                T=40.+97.*(r-.35-dm)
                D=18.-25.*p[46]**i-23.*(vc-195./240.*w)
                al=(T+D)/45.
                au=(3*H+.18*18.-T)/195.
                ac=(45*al+195*au)/240.-.3
                cm+=.1*vc+.005*ac
                vc+=.1*ac
                r+=.1*w+.005*(au-al)
                w+=.1*(au-al)
                total+=(cm-.8125*r)**2+p[47]*(vc-.8125*w)**2
                total+=p[57]*((cm+.8125*.2)**2+p[60]*vc**2)
                total+=p[58]*((r+.2)**2+p[61]*w**2)
            return total,cm,r

        np.testing.assert_allclose(cost(c)[1:],[ec,rp],atol=1e-9)
        np.testing.assert_allclose(cost(c+1.)[1:],[ec+de,rp+dr],atol=1e-9)
        self.assertAlmostEqual(cost(c+2.)[0],cost(c-2.)[0],places=8)
        self.assertLess(cost(c)[0],cost(c+2.)[0])

    def test_fallback_identical_to_previous(self):
        old=previous.initial(self.rho)
        rng=np.random.default_rng(6100)
        for i in range(150):
            self.v[:4]=rng.normal(0.,.2,(4,3))
            self.v[0,1]+=i*.02
            self.meas=rng.uniform(100.,205.,3)
            prev=previous.core(self.x,self.v,self.R,self.rho,self.meas,self.ref,old,self.K,
                               self.plane,np.array(old_options('joint')),self.cap)
            for a,b in zip(prev,self.tick('baseline')):
                np.testing.assert_allclose(a,b,atol=1.e-9)
            np.testing.assert_allclose(self.mem[:64],old,atol=1.e-9)

    def test_translation_and_reconstruction(self):
        self.x[0,:2]=[.08,-.05]
        self.mem[62,0]=1.
        self.meas[1]+=20.
        before=self.mem.copy()
        got=self.tick()
        np.testing.assert_allclose(self.mem[64,:2]-.8125*self.mem[65,:2],self.x[0,:2],atol=1.e-9)
        safety=self.mem[73].copy()
        self.x+=[202.,-3.,23.]
        self.ref[:3]+=[202.,-3.,23.]
        for a,b in zip(got,self.tick(mem=before)):
            np.testing.assert_allclose(a,b,atol=1.e-8)
        np.testing.assert_allclose(safety,before[73],atol=1.e-8)

    def test_activation_and_limits(self):
        rng=np.random.default_rng(6105)
        active=0.
        for j in range(400):
            self.meas=rng.uniform(100.,210.,3)
            self.v[:4]=rng.normal(0.,.2,(4,3))
            self.v[0,0]+=.025*j
            tilt=rng.uniform(-.2,.2,3)
            self.R[1:,0,0]=self.R[1:,2,2]=np.cos(tilt)
            self.R[1:,0,2]=np.sin(tilt)
            self.R[1:,2,0]=-np.sin(tilt)
            before=self.mem.copy()
            U,F,goal,z,gap,_=self.tick()
            self.assertTrue(np.all((U>0.)&(U<=792.10000001)))
            self.assertAlmostEqual(U@self.R[1:,2,2],3*z+min(0.,gap),places=7)
            self.assertLessEqual(np.linalg.norm(self.mem[58,:2]),90.00001)
            self.assertLessEqual(np.linalg.norm(F[:,:2]-before[3:6,:2],axis=1).max(),4.100001)
            self.assertLessEqual(np.linalg.norm(self.mem[40]-before[40]),.600001)
            self.assertTrue(0<=self.mem[73,2]<=1)
            active=max(active,self.mem[73,0])
        self.assertGreater(active,.8)

if __name__=='__main__':unittest.main()
