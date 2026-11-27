import sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]));import project_paths
from native_inner_force import NativeInnerForceModel,BoundedInnerAllocator
from constrained_allocation import wrench_matrix
class BoundedInnerTests(unittest.TestCase):
 def setup_case(self,offset):
  A=wrench_matrix(np.eye(3),np.array([[1.,-.5,-.5],[0,.866,-.866],[.5,.5,.5]]));ref=np.tile([0.,0.,150.],(3,1));q=ref/150.;s=BoundedInnerAllocator();s.force_model=NativeInnerForceModel(np.tile(np.eye(3),(3,1,1)),np.zeros((3,3,3)),np.tile(offset,(3,1)),q);return s,A,ref,q
 def test_keeps_directions_and_respects_exact_inner_budget(self):
  s,A,ref,q=self.setup_case([0,0,900.]);v=s.solve(A,A@ref.ravel(),np.zeros((3,3)),[931.95]*3,ref,q)
  np.testing.assert_allclose(v['mu']/np.linalg.norm(v['mu'],axis=1)[:,None],q,atol=1e-12);self.assertLessEqual(np.linalg.norm(s.force_model.vectors(v['mu']),axis=1).max(),.98*931.95+1e-6);self.assertGreater(np.linalg.norm(v['residual']),100.)
 def test_reports_unavoidable_perpendicular_force(self):
  s,A,ref,q=self.setup_case([1000,0,637.65])
  with self.assertRaisesRegex(RuntimeError,'内环请求力预算无解'):s.solve(A,A@ref.ravel(),np.zeros((3,3)),[931.95]*3,ref,q)
  self.assertEqual(s.last_failure['类型'],'方向保持分配不可行')
 def test_retains_hard_virtual_force_rate(self):
  s,A,ref,q=self.setup_case([0,0,0]);s.rate=100.;a=s.solve(A,A@ref.ravel(),np.zeros((3,3)),[1000.]*3,ref,q);b=s.solve(A,A@(ref+q*20).ravel(),np.zeros((3,3)),[1000.]*3,ref+q*20,q)
  self.assertLessEqual(np.linalg.norm(b['mu']-a['mu'],axis=1).max(),1.000001)
 def test_recorded_805N_solver_boundary_without_relaxation(self):
  import json
  v=json.loads((Path(__file__).parent/'fixtures/bounded_inner_805_recorded_failure.json').read_text(encoding='utf-8'));i=v['输入'];m=v['模型'];s=BoundedInnerAllocator(rate=i['rate'],ratio=i['ratio']);s.previous=np.asarray(i['previous']);s.force_model=NativeInnerForceModel(m['P'],m['D'],m['b'],m['body_axes'])
  out=s.solve(np.asarray(i['A']),np.asarray(i['w']),np.zeros_like(i['reference']),i['limits'],i['reference'],i['directions'],i['dt'])
  self.assertLess(out['violation'],1e-5);self.assertLessEqual(np.linalg.norm(out['mu']-np.asarray(i['previous']),axis=1).max(),i['rate']*i['dt']+1e-6)
 def test_small_active_set_solver_known_box_solution(self):
  from native_inner_force import small_box_least_squares
  x,_=small_box_least_squares(np.eye(3),np.array([3.,-2.,.5]),np.zeros(3),np.ones(3));np.testing.assert_allclose(x,[1,0,.5],atol=1e-12)
 def test_small_active_set_matches_independent_solver_on_regular_problems(self):
  from native_inner_force import small_box_least_squares
  from scipy.optimize import lsq_linear
  rng=np.random.default_rng(41022)
  for _ in range(12):
   C=rng.normal(size=(8,3));target=rng.normal(size=8);lo=np.full(3,-.5);hi=np.full(3,.7);x,_=small_box_least_squares(C,target,lo,hi);other=lsq_linear(C,target,bounds=(lo,hi),tol=1e-12)
   self.assertLessEqual(np.linalg.norm(C@x-target)**2,np.linalg.norm(C@other.x-target)**2+1e-9)
if __name__=='__main__':unittest.main()
