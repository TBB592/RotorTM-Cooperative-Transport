import sys,unittest
from pathlib import Path
root=Path(__file__).resolve().parents[1];sys.path.insert(0,str(root));import project_paths
import numpy as np
from corridor_environment import segment_hits_box,plan_3d,CorridorEnvironment
class CorridorTests(unittest.TestCase):
 def test_continuous_collision(self):
  self.assertTrue(segment_hits_box([0,0,0],[10,0,0],[[4,-1,-1],[6,1,1]],0))
  self.assertFalse(segment_hits_box([0,2,0],[10,2,0],[[4,-1,-1],[6,1,1]],0))
  self.assertTrue(segment_hits_box([0,2,0],[10,2,0],[[4,-1,-1],[6,1,1]],1.1))
 def test_detour(self):
  obs=[[[3,-1,-1],[5,1,3]]];p=plan_3d([0,0,0],[8,0,0],obs,.4,1,[-1,-4,-3,9,4,5])
  self.assertGreater(len(p),2)
  self.assertTrue(all(not segment_hits_box(a,b,obs[0],.4) for a,b in zip(p[:-1],p[1:])))
 def test_spatial_wrench(self):
  e=CorridorEnvironment({'障碍包围盒_米':[],'廊道扰动':{'区域_米':[[2,-2,-2],[6,2,2]],'外力世界系_牛':[0,3,0],'外力矩机体系_牛米':[.2,0,0],'过渡距离_米':1}})
  np.testing.assert_allclose(e.wrench([0,0,0],1)[0],0)
  self.assertGreater(e.wrench([4,0,0],1)[0][1],0)
  self.assertGreater(e.wrench([4,0,0],1)[1][0],0)
 def test_actual_tilt_supervision(self):
  from types import SimpleNamespace
  e=CorridorEnvironment({'障碍包围盒_米':[]});x=np.zeros(52);x[6]=np.cos(np.pi/4);x[7]=np.sin(np.pi/4)
  for i in range(3):x[13*(i+1)]=5*i;x[13*(i+1)+6]=1
  p=SimpleNamespace(nquad=3,rho_vec_list=np.zeros((3,3)),control_constraints={'载荷倾角限制_度':35.,'合力锥半角_度':25.})
  self.assertIn('载荷实际倾角超限',e.collision(x,p,.5,.5))
if __name__=='__main__':unittest.main()
