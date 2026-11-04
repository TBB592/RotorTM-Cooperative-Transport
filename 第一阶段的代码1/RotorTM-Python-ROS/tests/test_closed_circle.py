import sys,unittest
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT.parent),str(ROOT/'rotor_tm_traj/traj')]
from circle_mission import closed_circle_timing
from traj import traj

class ClosedCircleTests(unittest.TestCase):
    def test_custom_acceleration_period_and_radius_close_correctly(self):
        timing=closed_circle_timing(12.,turns=3,angular_acceleration=.12)
        q=traj();q.circle_angular_acceleration=.12;start=np.array([.2,-.1,1.4])
        q.circle(0,start,.7,12.,timing['cruise_duration_s'])
        self.assertAlmostEqual(q.tf,timing['total_duration_s'])
        points=[]
        for t in np.linspace(0,q.tf,3001):q.circle(t);points.append(q.state_struct['pos_des'].copy())
        np.testing.assert_allclose(points[-1],start,atol=1e-12)
        self.assertAlmostEqual(np.sum(np.linalg.norm(np.diff(points,axis=0),axis=1)),3*2*np.pi*.7,places=3)

    def test_acceleration_and_deceleration_count_toward_one_turn(self):
        d=closed_circle_timing(10.)
        self.assertAlmostEqual(d['cruise_duration_s']+d['ramp_duration_s'],10.)
        self.assertAlmostEqual(d['total_duration_s'],18.)
    def test_endpoint_does_not_depend_on_previous_sampling_time(self):
        q=traj();start=np.array([2.,-3.,1.2]);q.circle(0,start,1.,10.,2.)
        q.circle(q.tf-.25)
        q.circle(q.tf)
        np.testing.assert_allclose(q.state_struct['pos_des'],start,atol=1e-12)
        np.testing.assert_allclose(q.state_struct['vel_des'],0,atol=1e-12)
    def test_path_closes_continuously_and_traverses_circle(self):
        q=traj();start=np.array([0.,0.,1.]);q.circle(0,start,1.,10.,2.)
        points=[]
        for t in np.linspace(0,q.tf-1e-5,1001):
            q.circle(t);points.append(q.state_struct['pos_des'].copy())
        self.assertLess(np.linalg.norm(points[-1]-start),1e-8)
        self.assertGreater(np.ptp(np.array(points)[:,0]),1.99)
        self.assertGreater(np.ptp(np.array(points)[:,1]),1.99)
        self.assertAlmostEqual(np.sum(np.linalg.norm(np.diff(points,axis=0),axis=1)),2*np.pi,places=3)

    def test_two_turns_including_ramps_return_to_departure(self):
        d=closed_circle_timing(10.,turns=2)
        self.assertAlmostEqual(d['cruise_duration_s'],12.)
        self.assertAlmostEqual(d['total_duration_s'],28.)
        q=traj();start=np.array([0.,0.,1.]);q.circle(0,start,1.,10.,d['cruise_duration_s'])
        points=[]
        for t in np.linspace(0,q.tf,2001):
            q.circle(t);points.append(np.array(q.state_struct['pos_des']).copy())
        np.testing.assert_allclose(points[-1],start,atol=1e-12)
        self.assertAlmostEqual(np.sum(np.linalg.norm(np.diff(points,axis=0),axis=1)),4*np.pi,places=3)
