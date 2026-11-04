import sys,unittest
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'rotor_tm_traj/traj'))
from traj import traj
class CircleDerivativeTests(unittest.TestCase):
 def sample(self,t,kind='circle'):
  q=traj();start=np.array([0.,0.,1.,1.,0.,0.,0.])
  if kind=='circle':q.circle(0,start,1.,10.,10.);q.circle(t)
  else:q.circlewithrotbody(0,start,1.,np.zeros(3),10.,10.);q.circlewithrotbody(t)
  return {k:np.asarray(v).reshape(-1).copy() for k,v in q.state_struct.items()}
 def test_acceleration_matches_velocity_derivative_during_deceleration(self):
  for kind in ['circle','rotating_circle']:
   t=20.;h=1e-4;left=self.sample(t-h,kind);right=self.sample(t+h,kind);actual=self.sample(t,kind)
   finite_difference=(right['vel_des']-left['vel_des'])/(2*h)
   np.testing.assert_allclose(actual['acc_des'],finite_difference,atol=1e-6,err_msg=kind)
 def test_position_velocity_and_jerk_are_consistent_in_all_segments(self):
  for kind in ['circle','rotating_circle']:
   for t in [4.,12.,20.]:
    h=1e-4;left=self.sample(t-h,kind);right=self.sample(t+h,kind);a=self.sample(t,kind)
    np.testing.assert_allclose(a['vel_des'],(right['pos_des']-left['pos_des'])/(2*h),atol=1e-6)
    np.testing.assert_allclose(a['jrk_des'],(right['acc_des']-left['acc_des'])/(2*h),atol=1e-6)
if __name__=='__main__':unittest.main()