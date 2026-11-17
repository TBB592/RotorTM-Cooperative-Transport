import sys,unittest
from pathlib import Path
r=Path(__file__).resolve().parents[1];sys.path.insert(0,str(r));import project_paths
import numpy as np
from constrained_allocation import wrench_matrix
from spread_formation import spread_forces,hover_configuration
class SpreadTests(unittest.TestCase):
 def test_nullspace_does_not_change_wrench(self):
  rho=np.array([[1.4,-.7,-.7],[0,1.212435565,-1.212435565],[.5,.5,.5]])
  A=wrench_matrix(np.eye(3),rho);base=np.tile([0.,0.,147.15],3)
  mu,scale=spread_forces(np.eye(3),rho,base,[65]*3,[932]*3,25.,9.81)
  np.testing.assert_allclose(A@(mu.ravel()-base),0,atol=1e-8)
  self.assertGreater(scale,.99);self.assertGreater(mu[0,0],0)
 def test_reduces_spread_when_budget_tight(self):
  rho=np.array([[1.4,-.7,-.7],[0,1.212435565,-1.212435565],[.5,.5,.5]])
  mu,scale=spread_forces(np.eye(3),rho,np.tile([0.,0.,147.15],3),[65]*3,[785.]*3,40.,9.81)
  self.assertLess(scale,1.);self.assertTrue(np.all(np.linalg.norm(mu+[0,0,65*9.81],axis=1)<=785.+1e-7))
 def test_hover_geometry(self):
  rho=np.array([[1.4,-.7,-.7],[0,1.212435565,-1.212435565],[.5,.5,.5]])
  positions,forces=hover_configuration(rho,[5]*3,45.,[65]*3,25.,9.81)
  np.testing.assert_allclose(np.linalg.norm(positions-rho.T,axis=1),5.)
  np.testing.assert_allclose((forces-np.array([0,0,65*9.81])).sum(axis=0),[0,0,45*9.81],atol=1e-7)
if __name__=='__main__':unittest.main()
