import sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]));import project_paths
from norm_allocation import NormAllocator
from constrained_allocation import wrench_matrix
class NormAllocationTests(unittest.TestCase):
 def setup_problem(self):
  A=wrench_matrix(np.eye(3),np.array([[1.,-.5,-.5],[0,.866,-.866],[.5,.5,.5]]));mu=np.tile([0,0,150.],(3,1));q=mu/np.linalg.norm(mu,axis=1)[:,None];return A,mu,q
 def test_exact_and_capacity(self):
  A,mu,q=self.setup_problem();v=NormAllocator().solve(A,A@mu.ravel(),np.tile([0,0,637.65],(3,1)),[931.95]*3,mu,q)
  self.assertLess(np.linalg.norm(v['residual']),1e-5);self.assertLess(v['violation'],1e-6)
 def test_unreachable_wrench_retains_limits_and_residual(self):
  A,mu,q=self.setup_problem();w=A@mu.ravel();w[2]=3000
  v=NormAllocator().solve(A,w,np.tile([0,0,637.65],(3,1)),[931.95]*3,mu,q)
  self.assertGreater(np.linalg.norm(v['residual']),100.);self.assertLess(v['violation'],1e-6)
 def test_rate(self):
  A,mu,q=self.setup_problem();c=NormAllocator(rate=100.);a=c.solve(A,A@mu.ravel(),np.zeros((3,3)),[1000]*3,mu,q);ref=mu.copy();ref[:,2]+=20
  b=c.solve(A,A@ref.ravel(),np.zeros((3,3)),[1000]*3,ref,q)
  self.assertLessEqual(np.linalg.norm(b['mu']-a['mu'],axis=1).max(),1.00001)
if __name__=='__main__':unittest.main()
