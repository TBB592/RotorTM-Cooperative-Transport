"""Check the fixed-clock experiment and independent log reconstruction."""
import sys
from pathlib import Path
import unittest
import numpy as np

root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root),str(root/'tools/experiments')]
from plan_allocation_trial import spec,SEEDS
from plan_allocation_evidence import targets,align


class ExperimentTest(unittest.TestCase):
    def test_fixed_schedule_and_nominal_power(self):
        for seed in SEEDS:
            for mode in ('C','D','D14'):
                job,_=spec(seed,mode)
                cfg=job.case_config
                b=cfg['未知扰动控制']
                self.assertEqual(b['组'],'C' if mode=='C' else 'D')
                self.assertEqual(b['参考秒'],251.)
                self.assertEqual(cfg['执行器']['可用推力比例'],[1.]*3)
                self.assertFalse({'协同调速','爬升参考限速'} & b.keys())
                self.assertEqual('平衡分配' in b,mode!='C')
                self.assertEqual('余量控制' in b,mode!='C')
                self.assertEqual('单绳容错' in b,mode=='D14')
                self.assertEqual(job.seed,seed-1141)

    def test_drop_schedule_is_sensor_side_only(self):
        for mode in ('D','D14'):
            a=spec(7241,mode)[0].case_config
            b=spec(7241,mode,True)[0].case_config
            self.assertEqual(b['标量测力'].pop('失效区间'),[[2,145.,147.]])
            self.assertEqual(a['标量测力'].pop('失效区间'),[])
            self.assertEqual(a,b)

    def test_d14_only_changes_sensing(self):
        a=spec(7246,'D')[0].case_config
        b=spec(7246,'D14')[0].case_config
        self.assertEqual(b['未知扰动控制'].pop('单绳容错')['角动量样本数'],21)
        self.assertEqual(b['未知扰动控制'].pop('版本'),14)
        self.assertEqual(a['未知扰动控制'].pop('版本'),10)
        self.assertEqual(a,b)

    def test_reject_unreserved_seed_and_invalid_cases(self):
        for args in [(7251,'D'),(7241,'E'),(7241,'D',False,'../')]:
            with self.assertRaises(ValueError):
                spec(*args)

    def test_target_sign_and_missing_triplet(self):
        diag=np.zeros((2,36))
        diag[:,[11,21,31]]=-1.
        diag[:,34]=3.*(100.+5.-2.)
        q=np.zeros((2,3,3))
        q[:,:,2]=1.
        obs=np.zeros((2,10))
        obs[:,1:4]=100.
        obs[:,4:7]=1.
        obs[1,5]=0.
        obs[:,7:10]=-2.
        trim=np.full((2,4),5.)
        mask,mu=targets(q,diag,obs,trim)
        np.testing.assert_array_equal(mask,[True,False])
        np.testing.assert_allclose(mu[0],[[103.,0.,0.]]*3)
        self.assertTrue(np.isnan(mu[1]).all())
        with self.assertRaises(AssertionError):
            targets(q,diag,obs,trim+1.)

    def test_window_cannot_see_later_peaks(self):
        from plan_allocation_evidence import rolling_peak
        t=np.arange(60)*.05
        y=np.ones(60)
        y[41:]=20.
        self.assertIsNone(rolling_peak(t,y,1.95))
        self.assertAlmostEqual(rolling_peak(t,y,2.),1.)
        self.assertGreater(rolling_peak(t,y,2.05),1.)

    def test_reject_misaligned_timestamps(self):
        with self.assertRaises(AssertionError):
            align(np.array([1.]),np.array([[1.01,4.]]))
