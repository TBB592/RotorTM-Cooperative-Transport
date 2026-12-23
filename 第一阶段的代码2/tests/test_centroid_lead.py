"""Numerical reference tests for the offline response-time diagnostic."""
from pathlib import Path
import sys
import unittest
from scipy.integrate import solve_ivp
from scipy.optimize import linprog
import numpy as np
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root))
sys.path.insert(0,str(root/'tools/experiments'))
import project_paths
from centroid_lead import kernel, first_lead, best_reduction, DT


class LeadTest(unittest.TestCase):
    def test_against_continuous_two_body_integration(self):
        def ode(t,y):
            x,w,u,v,h,d=y
            line=90.*(u-x)
            return np.array([w,(line-24.*w)/45.,v,(3.*h-line-8.*v)/195.,d,49.*(1.-h)-14.*d])
        t=np.arange(1,401)*DT
        ref=solve_ivp(ode,(0.,4.),np.zeros(6),t_eval=t,rtol=1e-10,atol=1e-13)
        np.testing.assert_allclose(np.cumsum(kernel(90.,24.,7.,400)),ref.y[0],atol=1.e-9)

    def test_against_independent_linear_program(self):
        for n in (90,180):
            seq=np.linspace(-35.,60.,n+1)
            h=kernel(90.,24.,7.,n)
            diff=np.eye(n)-np.eye(n,k=-1)
            start=np.zeros(n)
            start[0]=seq[0]
            # Scale the objective to retain the small early impulse coefficients in HiGHS.
            scale=1.e8
            sol=linprog(scale*h[::-1],A_ub=np.vstack((diff,-diff)),b_ub=np.r_[start,-start]+410*DT,
                        bounds=(-91.,91.),method='highs')
            self.assertTrue(sol.success)
            self.assertAlmostEqual(best_reduction(seq,n+1,n,h,91.),seq[1:]@h[::-1]-sol.fun/scale,places=7)

    def test_minimum_lookback(self):
        p=(90.,24.,7.)
        signal=np.zeros(405)
        lead=first_lead(signal,401,.5,p,90.)
        n=round(lead/DT)
        self.assertGreaterEqual(best_reduction(signal,401,n,kernel(*p,400),90.),.5)
        self.assertLess(best_reduction(signal,401,n-1,kernel(*p,400),90.),.5)
        self.assertEqual(first_lead(signal,401,0.,p,90.),0.)
        self.assertIsNone(first_lead(signal,401,1000.,p,90.))


class ForceSplitTest(unittest.TestCase):
    def test_scalar_direction_and_slack(self):
        from centroid_tracking import split
        f=np.array([[4.,0.,0.],[0.,3.,0.],[0.,0.,0.]])
        g=np.array([[3.,0.,0.]]*3)
        total,magnitude,direction=split(f,g)
        np.testing.assert_allclose(total,[1.,18.,9.])
        np.testing.assert_allclose(magnitude,[1.,0.,9.])
        np.testing.assert_allclose(direction,[0.,18.,0.])
