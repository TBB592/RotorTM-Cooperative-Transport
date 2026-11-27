import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
from wind_course import configure_wind_course

class DiagonalReference:
 motion_duration=25.
 def sample(self,t):
  return (np.array([t,0.,t]),)

class WindCourseTests(unittest.TestCase):
 def test_sloped_route_uses_arc_distance_instead_of_x_width(self):
  cfg={'廊道扰动':{'区域_米':[[2.,-3.,0.],[22.,3.,50.]],'参考穿越距离_米':20.}}
  original=cfg['廊道扰动']['区域_米']
  configure_wind_course(cfg, DiagonalReference())
  self.assertAlmostEqual(cfg['廊道扰动']['区域_米'][1][0],2.+20./np.sqrt(2),places=8)
  self.assertEqual(original[1][0],22.)

 def test_rejects_route_leaving_wind_region_side_early(self):
  cfg={'廊道扰动':{'区域_米':[[2.,-3.,0.],[22.,3.,8.]],'参考穿越距离_米':20.}}
  with self.assertRaises(ValueError):
   configure_wind_course(cfg, DiagonalReference())

 def test_historical_map_remains_unchanged(self):
  cfg={'廊道扰动':{'区域_米':[[2.,-3.,0.],[22.,3.,50.]]}}
  configure_wind_course(cfg, DiagonalReference())
  self.assertEqual(cfg['廊道扰动']['区域_米'][1][0],22.)

if __name__=='__main__':
 unittest.main()
