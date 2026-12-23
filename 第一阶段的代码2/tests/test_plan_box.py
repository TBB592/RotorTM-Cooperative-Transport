"""The trial solver must reproduce the original box solution and physical bounds."""
import sys
from pathlib import Path
import unittest
import numpy as np
from scipy.optimize import lsq_linear

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root))
import project_paths
from native_inner_force import small_box_least_squares
from plan_box import solve_three


class BoxTests(unittest.TestCase):
    def test_correct_faces_in_all_27_cases(self):
        import itertools
        for signs in itertools.product([-1.,0.,1.],repeat=3):
            x,count=solve_three(np.eye(3),2.*np.array(signs),-np.ones(3),np.ones(3))
            np.testing.assert_allclose(x,signs,atol=1.e-12)
            self.assertGreaterEqual(count,1)

    def test_mixed_cases_match_two_independent_algorithms(self):
        rng=np.random.default_rng(7246)
        for _ in range(240):
            C=np.vstack((rng.normal(size=(9,3)),np.eye(3)))
            y=rng.normal(size=12)*rng.uniform(.1,7.)
            lo=-rng.uniform(.035,.25,size=3)
            hi=rng.uniform(.035,.25,size=3)
            x,_=solve_three(C,y,lo,hi)
            ref,_=small_box_least_squares(C,y,lo,hi)
            alt=lsq_linear(C,y,bounds=(lo,hi),method='bvls',tol=1.e-12)
            self.assertTrue(alt.success)
            np.testing.assert_allclose(x,ref,rtol=0.,atol=1.e-10)
            np.testing.assert_allclose(x,alt.x,rtol=0.,atol=1.e-10)
            self.assertTrue(((x>=lo)&(x<=hi)).all())

    def test_fixed_and_near_boundary(self):
        C=np.eye(3)
        x,_=solve_three(C,np.array([-2.,.2,4.]),np.array([.1,-1.,-1.]),np.array([.1,.2,1.]))
        np.testing.assert_allclose(x,[.1,.2,1.])
        x,_=solve_three(C,np.array([-1.-1.e-12,0.,1.]),-np.ones(3),np.ones(3))
        np.testing.assert_array_equal(x,[-1.,0.,1.])

    def test_no_silent_relaxation(self):
        with self.assertRaises(ValueError):
            solve_three(np.eye(3),np.ones(3),np.ones(3),np.zeros(3))
        with self.assertRaises(ValueError):
            solve_three(np.eye(3),np.array([np.nan,1.,2.]),-np.ones(3),np.ones(3))
