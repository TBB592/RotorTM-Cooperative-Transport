"""Numerical tests for displacement accounting and control-only replay."""
from pathlib import Path
import sys
import unittest

import numpy as np

root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root),str(root/'tools/experiments')]
from plan_force_balance import M,decompose,integrate


class BalanceTests(unittest.TestCase):
    def test_constant_and_linear_forces_on_irregular_grid(self):
        t=np.array([142.,142.005,142.225,143.2,144.])
        a=np.array([12.,-21.,0.])
        b=np.array([-17.,20.,-9.])
        h=t[-1]-t[0]
        u=a+(t-t[0])[:,None]*b
        np.testing.assert_allclose(integrate(t,u),(h*h*a/2.+h**3*b/6.)/M,
                                   atol=1.e-12,rtol=0.)

    def test_sign_and_direction_separation(self):
        goal=np.array([[[0.,0.,100.]]*3])
        scalar,direction=decompose(goal*.75,goal)
        np.testing.assert_allclose(scalar,[[0.,0.,-75.]])
        np.testing.assert_allclose(direction,0.)
        lateral=np.array([[[60.,0.,80.]]*3])
        scalar,direction=decompose(lateral,goal)
        np.testing.assert_allclose(scalar,0.)
        np.testing.assert_allclose(direction,[[180.,0.,-60.]])

    def test_equal_and_opposite_contributions(self):
        rng=np.random.default_rng(7241)
        a=rng.normal(size=(201,3,3))*100.
        b=rng.normal(size=(201,3,3))*100.
        x,y=decompose(a,b)
        u,v=decompose(b,a)
        np.testing.assert_allclose(x+y,(a-b).sum(axis=1),atol=1.e-10,rtol=0.)
        np.testing.assert_allclose(x,-u)
        np.testing.assert_allclose(y,-v)

    def test_samplewise_identity_on_d_development_trace(self):
        from plan_allocation_trial import DATA
        from plan_force_balance import account
        from types import SimpleNamespace
        from plan_allocation_evidence import table
        cases=list((DATA/'首批').glob('7246_D_正常测力/第*'))
        if not cases:self.skipTest('optional 7246 development logs not installed')
        # Synthetic splitting of the nominal term must leave the sum invariant.
        x=table(cases[0],'中文采样数据')
        from scipy.interpolate import CubicHermiteSpline
        route=SimpleNamespace(path=CubicHermiteSpline(x[:,0],x[:,4:7],x[:,15:18]))
        team=SimpleNamespace(nominal=lambda t:np.zeros((len(t),3)),static=np.zeros((3,3)))
        rows,z=account(cases[0],7246,(route,team))
        self.assertEqual(len(rows),3)
        self.assertTrue(np.isfinite(z).all())
        for row in rows:
            self.assertLess(row['三维残差模米'],.05)
            self.assertAlmostEqual(row['投影增量米'],sum(row[k] for k in
                ('起点速度项米','名义与观测剩余项米','编队滤波差米','基础绳力限速差米',
                 '轴向分配修正米','拉力偏差贡献米','绳向偏差贡献米','采样残差投影米')),places=8)

    def test_reject_slack(self):
        with self.assertRaises(ValueError):
            decompose(np.zeros((1,3,3)),np.ones((1,3,3)))
