import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
from research_experiment import make_actuators
from transport_capacity import equilibrium


class ReserveTests(unittest.TestCase):
    def setUp(self):
        self.team = [SimpleNamespace(maxF=100.,I=np.eye(3)) for _ in range(3)]

    def make(self, **options):
        return make_actuators(dict(启用=True, **options),None,self.team,[80.]*3)

    def test_default_unchanged(self):
        np.testing.assert_equal(self.make().limits,[100.]*3)

    def test_asymmetric_limit(self):
        a = self.make(可用推力比例=[1.,1.,.9],时间常数_秒=0.)
        thrust,_ = a.step([95.]*3,np.zeros((3,3)),.01)
        np.testing.assert_allclose(thrust,[95.,95.,90.])
        self.assertTrue(a.saturated)
        self.assertEqual(self.team[-1].maxF,100.)

    def test_mass_comparison(self):
        base = dict(机重_千克=[65.]*3,重力=9.81,单机预算_牛=[931.95]*3,绳长_米=[5.]*3,
                    吊点_米=[[1.4,0,.5],[-.7,1.212435565,.5],[-.7,-1.212435565,.5]])
        base['载荷质量_千克']=45.
        cfg = dict(真实载荷质量_千克=45.,统一基准=base,真实参数组=dict(几何=dict(名义绳索张开角_度=25.)))
        a = equilibrium(cfg,45.)
        self.assertAlmostEqual(a["每机静推力牛"][0],787.794,places=3)
        self.assertFalse(a["等分斜绳超预算"])
        self.assertLess(a["同形张开机距上界米"],12)
        b = equilibrium(cfg,600.)
        self.assertTrue(b["竖直总预算不足"])
        self.assertAlmostEqual(b["仅竖直平衡每机平均需牛"],2599.65)
        with self.assertRaises(ValueError):
            equilibrium(cfg,float("nan"))
        base["吊点_米"][0][0]=1.
        with self.assertRaises(ValueError):
            equilibrium(cfg,45.)

    def test_invalid(self):
        for bad in ([.9],.9,[1.,1.,1.1],[1.,1.,0.],[1.,1.,np.nan]):
            with self.assertRaises(ValueError):
                self.make(可用推力比例=bad)
        with self.assertRaises(ValueError):
            make_actuators(dict(启用=False,可用推力比例=[.9]*3),None,self.team,[80.]*3)
