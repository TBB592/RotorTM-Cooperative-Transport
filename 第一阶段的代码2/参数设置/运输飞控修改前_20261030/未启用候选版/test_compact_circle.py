import math,sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).parent/'RotorTM-Python-ROS/rotor_tm_traj/traj'))
from circle_mission import closed_circle_timing,compact_speed_shape
from traj import traj


class CompactCircleTests(unittest.TestCase):
    def test_requested_1p2_speed_fits_two_turns_with_same_peak_acceleration(self):
        a=math.pi/40;omega=1.2
        t=closed_circle_timing(2*math.pi/omega,2,a,'compact_scurve',.12)
        self.assertGreater(t['cruise_duration_s'],0)
        samples=np.array([compact_speed_shape(u) for u in np.linspace(0,1,1001)])
        self.assertLessEqual(float(samples[:,2].max())*omega/t['ramp_duration_s'],1.875*a+1e-12)
        self.assertLessEqual(float(abs(samples[:,3]).max())*omega/t['ramp_duration_s']**2,.12+1e-12)

    def test_shape_analytic_derivatives_and_boundary_values(self):
        np.testing.assert_allclose(compact_speed_shape(0),[0,0,0,0],atol=1e-12)
        np.testing.assert_allclose(compact_speed_shape(1),[.5,1,0,0],atol=1e-12)
        for u in [.1,.2,.4,.8,.9]:
            h=1e-5;l=np.array(compact_speed_shape(u-h));r=np.array(compact_speed_shape(u+h));v=np.array(compact_speed_shape(u))
            np.testing.assert_allclose((r[:3]-l[:3])/(2*h),v[1:],atol=1e-3)

    def test_actual_generator_closes_and_has_derivative_consistency(self):
        period=2*math.pi/1.2;t=closed_circle_timing(period,2,profile='compact_scurve')
        q=traj();q.circle_profile='compact_scurve';q.circle_angular_jerk_limit=.12
        q.circle(0,np.array([0.,0.,1.]),1.,period,t['cruise_duration_s'])
        self.assertAlmostEqual(q.tf,t['total_duration_s'])
        for stamp in [1.,t['ramp_duration_s']*.2,t['ramp_duration_s']*.8,q.tf-1]:
            h=1e-4;q.circle(stamp-h);left={k:np.array(v).reshape(-1).copy() for k,v in q.state_struct.items()}
            q.circle(stamp+h);right={k:np.array(v).reshape(-1).copy() for k,v in q.state_struct.items()}
            q.circle(stamp)
            for src,dst in [('pos_des','vel_des'),('vel_des','acc_des'),('acc_des','jrk_des')]:
                np.testing.assert_allclose((right[src]-left[src])/(2*h),np.array(q.state_struct[dst]).reshape(-1),atol=2e-4)
        q.circle(q.tf);np.testing.assert_allclose(q.state_struct['pos_des'],[0,0,1],atol=1e-10)


if __name__=='__main__':unittest.main()
