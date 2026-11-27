import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import project_paths  # activates the project source folders
from corridor_environment import CorridorEnvironment
from mountain_mission import MountainEnvironment

class PayloadGeometryClearanceTests(unittest.TestCase):
 def setUp(self):
  self.state=np.zeros(13)
  q=Rotation.from_euler('z',90.,degrees=True).as_quat()
  self.state[6:10]=q[[3,0,1,2]]
  self.parameters=SimpleNamespace(nquad=0,rho_vec_list=np.empty((3,0)),
        vehicle_geometry={'几何中心相对质心_米':[1.,0.,0.]})

 def test_corridor_applies_rotated_offset(self):
  env=CorridorEnvironment({'障碍包围盒_米':[[[-.1,.9,-.1],[.1,1.1,.1]]]})
  self.assertIn('箱体保守球包络/障碍0',env.collision(self.state,self.parameters,.1,.15))

 def test_mountain_applies_rotated_offset(self):
  env=MountainEnvironment({'障碍包围盒_米':[],'圆柱障碍_米':[[0.,1.,.1,-.5,.5]],
        '山地':{'底高_米':-3.,'山高_米':1.,'中心XY_米':[10.,10.],'尺度XY_米':[2.,2.]}})
  self.assertIn('箱体圆柱包络碰撞',env.collision(self.state,self.parameters,.1,.15))

if __name__=='__main__':
 unittest.main()
