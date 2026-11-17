import sys,unittest
from pathlib import Path
r=Path(__file__).resolve().parents[1];sys.path.insert(0,str(r));import project_paths
import numpy as np
from mountain_mission import segment_hits_cylinder,SmoothPathMission,terrain_clear
class MountainTests(unittest.TestCase):
 def test_cylinder_crossing_and_overflight(self):
  c=[5,0,1,0,8]
  self.assertTrue(segment_hits_cylinder([0,0,4],[10,0,4],c,0))
  self.assertFalse(segment_hits_cylinder([0,0,10],[10,0,10],c,0))
  self.assertTrue(segment_hits_cylinder([0,2,4],[10,2,4],c,1.1))
 def test_smooth_limits_and_nonstop(self):
  m=SmoothPathMission([[0,0,0],[30,5,8],[60,0,15]],5.,1.,.5,5.)
  for v in m.sample(0)[1:3]:np.testing.assert_allclose(v,0,atol=1e-8)
  for v in m.sample(m.motion_duration)[1:3]:np.testing.assert_allclose(v,0,atol=1e-8)
  samples=[m.sample(t) for t in np.linspace(0,m.motion_duration,1001)]
  for k,cap in [(1,5),(2,1),(3,.5)]:self.assertLessEqual(max(np.linalg.norm(s[k]) for s in samples),cap+1e-7)
  self.assertGreater(np.linalg.norm(m.sample(m.motion_duration*.5)[1]),.1)
 def test_flat_summit(self):
  from mountain_mission import height
  s={'底高_米':-12.,'山高_米':100.,'中心XY_米':[340,0],'尺度XY_米':[100,90],'平台高度_米':68.}
  np.testing.assert_allclose(height([[340,0],[350,10],[330,-10]],s),68.)
  self.assertLess(height([450,0],s),68.)
  self.assertFalse(terrain_clear([330,0,67],[350,0,67],s,1.))
 def test_terrain(self):
  s={'底高_米':0.,'山高_米':30.,'中心XY_米':[0,0],'尺度XY_米':[30,30]}
  self.assertFalse(terrain_clear([-10,0,10],[10,0,10],s,1.))
  self.assertTrue(terrain_clear([-10,0,40],[10,0,40],s,1.))
 def test_endpoint_can_use_feasible_neighbor(self):
  from corridor_environment import plan_3d
  hill={'底高_米':0.,'山高_米':30.,'中心XY_米':[10,0],'尺度XY_米':[30,30]}
  path=plan_3d([0,0,40],[10,0,36.5],[],0,2,[0,-4,0,12,4,44],extra_clear=lambda a,b:terrain_clear(a,b,hill,6.))
  np.testing.assert_allclose(path[-1],[10,0,36.5])
  self.assertTrue(all(terrain_clear(a,b,hill,6.) for a,b in zip(path[:-1],path[1:])))
if __name__=='__main__':unittest.main()
