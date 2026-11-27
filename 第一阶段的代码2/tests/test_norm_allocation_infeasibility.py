import sys,unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]));import project_paths
from norm_allocation import NormAllocator
from constrained_allocation import wrench_matrix
class AllocationInfeasibilityTests(unittest.TestCase):
 def problem(self):
  A=wrench_matrix(np.eye(3),np.array([[1.,-.5,-.5],[0,.866,-.866],[.5,.5,.5]]));mu=np.tile([0,0,150.],(3,1));q=mu/np.linalg.norm(mu,axis=1)[:,None];return A,mu,q
 def test_disjoint_capacity_and_rate_balls_have_explicit_certificate(self):
  A,mu,q=self.problem();s=NormAllocator(rate=100.);s.solve(A,A@mu.ravel(),np.tile([0,0,637.65],(3,1)),[931.95]*3,mu,q)
  previous=s.previous.copy()
  with patch('norm_allocation.minimize',side_effect=AssertionError('Disjoint balls must be detected before an optimizer')):
   with self.assertRaisesRegex(RuntimeError,'预算与速率'):
    s.solve(A,A@mu.ravel(),np.tile([0,0,800.],(3,1)),[931.95]*3,mu,q)
  np.testing.assert_array_equal(s.previous,previous)
  self.assertEqual(s.last_failure['类型'],'预算与速率约束无交集')
  self.assertGreater(min(s.last_failure['必要可行性越界_牛']),30.)
  self.assertEqual(len(s.last_failure['输入']['A']),6)
 def test_feasible_solve_does_not_report_failure(self):
  A,mu,q=self.problem();s=NormAllocator();s.solve(A,A@mu.ravel(),np.tile([0,0,637.65],(3,1)),[931.95]*3,mu,q)
  self.assertIsNone(s.last_failure)
 def test_active_but_feasible_allocation_preserves_requested_wrench(self):
  A,mu,_=self.problem();radial=np.array([[1.,0.],[-.5,.866],[-.5,-.866]]);radial/=np.linalg.norm(radial,axis=1)[:,None]
  reference=np.column_stack([200*radial,np.full(3,150.)]);q=reference/np.linalg.norm(reference,axis=1)[:,None];bias=np.tile([0,0,637.65],(3,1))
  v=NormAllocator().solve(A,A@reference.ravel(),bias,[820.]*3,reference,q)
  self.assertEqual(v['code'],1);self.assertLess(np.linalg.norm(v['residual']),1e-5);self.assertLess(v['violation'],1e-5);self.assertGreater(np.linalg.norm(v['mu']-reference),1.)
if __name__=='__main__':unittest.main()
