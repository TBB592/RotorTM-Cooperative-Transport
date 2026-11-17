import sys,unittest
from pathlib import Path
import numpy as np
r=Path(__file__).resolve().parents[1];sys.path.insert(0,str(r));import project_paths
from mountain_mission import random_cylinders,StopWaypointMission
class RandomObstacleTests(unittest.TestCase):
 def test_fixed_height_astar_bypasses_cylinder(self):
  from corridor_environment import plan_3d
  from mountain_mission import segment_hits_cylinder
  c=[10,0,2,-5,5]
  clear=lambda a,b:not segment_hits_cylinder(a,b,c,1.)
  path=plan_3d([0,0,0],[20,0,0],[],1.,1.,[0,-8,0,20,8,0],extra_clear=clear)
  self.assertGreater(max(abs(path[:,1])),2.9);np.testing.assert_allclose(path[:,2],0)
  self.assertTrue(all(clear(a,b) for a,b in zip(path[:-1],path[1:])))
 def test_seed_is_reproducible(self):
  s={'数量':10,'随机种子':23,'区域XY_米':[[25,-45],[145,45]],'半径范围_米':[1.5,3.],'高度范围_米':[10,18],'最小中心距离_米':10.}
  hill={'底高_米':-12.,'山高_米':100.,'中心XY_米':[340,0],'尺度XY_米':[100.,90.],'平台高度_米':68.}
  a=random_cylinders(s,hill);self.assertEqual(a,random_cylinders(s,hill));self.assertEqual(len(a),10)
  s['随机种子']=24;self.assertNotEqual(a,random_cylinders(s,hill))
  for i,x in enumerate(a):
   self.assertTrue(1.5<=x[2]<=3.)
   for y in a[:i]:self.assertGreaterEqual(np.linalg.norm(np.asarray(x[:2])-y[:2]),10.)
 def test_no_silent_obstacle_drop(self):
  s={'数量':4,'随机种子':0,'区域XY_米':[[0,0],[1,1]],'半径范围_米':[1,1],'高度范围_米':[1,1],'最小中心距离_米':10.}
  with self.assertRaises(ValueError):random_cylinders(s,{'底高_米':0.,'山高_米':1.,'中心XY_米':[0,0],'尺度XY_米':[1,1]})
 def test_safe_segments_stop_without_overshoot(self):
  m=StopWaypointMission([[0,0,0],[20,0,0],[20,20,0]],5,2,2,3)
  for t in np.linspace(0,m.motion_duration,1001):
   p,v,a,j=m.sample(t);self.assertTrue((p>=-1e-8).all() and (p<=20+1e-8).all());self.assertLessEqual(np.linalg.norm(v),5+1e-8)
  p,v,a,j=m.sample(m.ends[0]);np.testing.assert_allclose(p,[20,0,0]);np.testing.assert_allclose(v,0,atol=1e-9);np.testing.assert_allclose(a,0,atol=1e-9)
if __name__=='__main__':unittest.main()
