import json
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import project_paths
from impulse_compensation import ImpulseCompensation
from force_measurements import ForcePacket
from mountain_physics import box_drag, payload_wrench, set_drag
from mountain_profile import independent_parameters, check_baseline
from mountain_mission import MountainEnvironment
from actuator_dynamics import AggregateActuators
from spread_formation import hover_configuration


class MountainTests(unittest.TestCase):
    def setUp(self):
        d=ROOT/'参数设置'
        self.spec=json.loads((d/'冲量与绳向候选.json').read_text(encoding="utf8"))
        self.path=d/self.spec["重载基准"]
        self.p,self.u=independent_parameters(self.path)
        self.observer=ImpulseCompensation(self.p,self.u,self.spec['冲量补偿'],.04)
        self.env=MountainEnvironment(json.loads((d/'运输任务/山地圆柱运输任务.json').read_text(encoding='utf8')))
        set_drag(self.env,self.spec)

    def test_different_budget_rejected(self):
        self.u[2].maxF+=1
        with self.assertRaises(ValueError):
            check_baseline(self.path,self.spec,self.p,self.u)

    def test_drag_in_still_air_and_no_double_count(self):
        s=np.zeros(13);s[6]=1;s[3]=6
        force,_,flow=payload_wrench(self.env,s,1.,self.p.vehicle_geometry)
        self.assertAlmostEqual(force[0],-.5*1.225*1.05*3*36)
        self.assertEqual(np.linalg.norm(flow),0)
        s[:3]=[215,0,40]
        s[3:6]=self.env.wrench(s[:3],0.,velocity_field=True)[0]
        f,_,_=payload_wrench(self.env,s,0.,self.p.vehicle_geometry)
        np.testing.assert_allclose(f,0.,atol=1e-10)

    def test_drag_rotates_and_scales_with_speed_squared(self):
        v=np.array([2.,0,0])
        f=lambda v,R:box_drag(v,R,[4,3,1],1.,1.)
        np.testing.assert_allclose(f(2*v,np.eye(3)),4*f(v,np.eye(3)))
        np.testing.assert_allclose(f(v,Rotation.from_euler('z',90,degrees=True).as_matrix()),[8,0,0],atol=1.e-10)

    def test_delay_alignment_ignores_more_recent_force(self):
        obs=self.observer
        for i in range(25):
            force=np.array([10. if i<=20 else 200.,0.,self.p.mass*self.p.grav])
            packet=ForcePacket(.01*i,np.tile(force/3,(3,1)),[True]*3)
            obs.observe(.01*i,np.array([max(i-4,0)*.01,0.,0.]),packet)
            self.assertEqual(obs.ready,i==24)
        np.testing.assert_allclose(obs.estimate,[self.p.mass-10,0,0],atol=1.e-10)
        obs.observe(.25,np.zeros(3),None)
        self.assertFalse(obs.ready)
        np.testing.assert_array_equal(obs.estimate,0.)

    def test_common_scale_and_invalid_baseline(self):
        p=self.p;obs=self.observer
        _,hover=hover_configuration(p.rho_vec_list,p.cable_length,p.mass,[a.mass for a in self.u],25.,p.grav)
        obs.ready=True;obs.clock=0.;obs.estimate=np.array([0.,0.,-60.])
        base=np.tile([0.,0.,self.u[0].maxF-.05],(3,1))
        adjusted=obs.correct(base,hover)
        self.assertLess(obs.rows[-1][6],1.)
        self.assertTrue(np.all(np.linalg.norm(adjusted,axis=1)<=obs.limits))
        np.testing.assert_allclose(obs.correct(base*2,hover),base*2)
        self.assertEqual(obs.rows[-1][7],0)

    def test_rate_and_hard_limits_are_separate(self):
        a=AggregateActuators([10],[[1,1,1]],tau=0,force_rate=1.,moment_rate=1.)
        force,_=a.step([5],np.zeros((1,3)),.01)
        self.assertAlmostEqual(force[0],.01)
        self.assertEqual((a.rate_count,a.hard_count),(1,0))
        a.step([20],np.zeros((1,3)),.01)
        self.assertEqual((a.rate_count,a.hard_count),(2,1))
        with self.assertRaises(ValueError):
            AggregateActuators([np.nan],[[1,1,1]])
