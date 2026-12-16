import json
from pathlib import Path
import sys
import unittest
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import project_paths
from mountain_physics import set_drag, line_drag, projected_drag
from mountain_mission import MountainEnvironment
from mountain_profile import independent_parameters
from spread_formation import hover_configuration
from force_measurements import SimulatedLoadCells

try:
    import geometry_msgs
    ROS=True
except ImportError:
    ROS=False


def environment(case="静风"):
    base=ROOT/"参数设置"
    env=MountainEnvironment(json.loads((base/"运输任务/山地圆柱运输任务.json").read_text(encoding="utf8")))
    cfg=json.loads((base/("分部气动"+case+".json")).read_text(encoding="utf8"))
    set_drag(env,cfg)
    return env


class AirTests(unittest.TestCase):
    def setUp(self):
        self.p,team=independent_parameters(ROOT/"参数设置/重载张开队形研究配置/profile.json")
        self.x=np.zeros((4,13))
        self.x[:,6]=1.
        p=self.p
        self.x[1:,:3],_=hover_configuration(p.rho_vec_list,p.cable_length,p.mass,[q.mass for q in team],25.,p.grav)
        self.x[:,:3]+=[215,0,15]
        self.env=environment()

    def evaluate(self,env=None):
        return (env or self.env).air.evaluate(self.x.ravel(),3.,self.p,[False]*3)

    def test_calm_even_in_corridor(self):
        for component in self.evaluate():
            np.testing.assert_allclose(component,0.)
        self.x[:,3]=5.
        f,t,u=self.evaluate()
        air=self.env.air
        self.assertTrue(np.all(np.sum(air.forces*air.velocities,axis=1)<0))
        self.assertAlmostEqual(air.bodies[0,0],-.5*1.225*.44*25.)
        np.testing.assert_allclose(f+u.sum(axis=0),air.forces.sum(axis=0))
        original=air.forces.copy()
        self.x[:,3]=10.
        self.evaluate()
        np.testing.assert_allclose(air.forces,4*original)

    def test_orientation_and_crossflow(self):
        rotation=Rotation.from_euler("z",[90.],degrees=True).as_matrix()
        np.testing.assert_allclose(projected_drag([[2.,0.,0.]],rotation,[1.,2.,3.],1.),[[4.,0.,0.]])
        f=line_drag(np.array([[0.,0.,5.],[3.,0.,4.]]),np.array([[0.,0.,5.]]*2),1.,.01,1.2)
        np.testing.assert_allclose(f,[[0.,0.,0.],[.27,0.,0.]])

    def test_gust_is_additional_and_local(self):
        zone=environment("风廊")
        self.x[:,0]-=10.
        self.evaluate(zone)
        self.assertEqual(np.linalg.norm(zone.air.wind),0.)
        self.assertGreater(np.linalg.norm(zone.air.winds[1]),0.)
        self.assertEqual(np.linalg.norm(zone.air.winds[2]),0.)
        self.x[:,0]+=10.
        self.evaluate(zone)
        strong=environment("强风")
        self.evaluate(strong)
        np.testing.assert_allclose(strong.air.wind,zone.air.wind*1.45)
        np.testing.assert_allclose(strong.air.box,zone.air.box*1.45**2)

    def test_midpoint_work_and_slack(self):
        self.x[:,3:6]=[2.,4.,.1]
        self.x[0,10:13]=[.3,-.2,.06]
        self.x[1,4]+=2.
        air=self.env.air
        f,t,u=air.evaluate(self.x.ravel(),0.,self.p,[False,True,False])
        np.testing.assert_allclose(air.lines[1],0.)
        work=f@self.x[0,3:6]+t@self.x[0,10:13]+(u*self.x[1:,3:6]).sum()
        self.assertAlmostEqual(work,(air.velocities*air.forces).sum())

    def test_uniform_wind_and_equal_velocity(self):
        self.env.air.background=np.array([3.,1.,-.2])
        self.x[:,3:6]=self.env.air.background
        self.evaluate()
        np.testing.assert_allclose(self.env.air.forces,0.,atol=1.e-12)

    @unittest.skipUnless(ROS,"requires native ROS")
    def test_native_balance_with_air_and_slack(self):
        from synchronous_transport import load_parameters,UpstreamPlant
        from rotor_tm_utils import utilslib
        p,u=load_parameters(ROOT/"参数设置/重载张开队形研究配置/profile.json")
        plant=UpstreamPlant(p,u)
        x=plant.state
        turn=Rotation.from_euler("xyz",[.11,-.07,.4])
        R=turn.as_matrix()
        for s in x.reshape(-1,13):
            s[:3]=R@s[:3]+[215.,0.,20.]
            s[6:10]=(turn*Rotation.from_quat(s[[7,8,9,6]])).as_quat()[[3,0,1,2]]
            s[3:6]=[2.,-.1,.7]
        for mask in ([0,0,0],[1,0,0],[1,1,1]):
            plant.model.cable_is_slack=np.array(mask)
            env=environment("风廊")
            f,t=env.apply(plant,1.1)
            dx=plant.integration.consistent_rhs(0,x)
            cells=SimulatedLoadCells(noise=0.).sample(plant,0.).forces
            for i,craft in enumerate(u):
                k=13*(i+1)
                thrust=utilslib.QuatToRot(x[k+6:k+10])[:,2]*plant.model.uav_F[i]
                np.testing.assert_allclose(thrust+plant.model.air_force[i]-cells[i],
                    craft.mass*(dx[k+3:k+6]+[0,0,craft.grav]),atol=1e-8)
                if mask[i]:
                    np.testing.assert_allclose(cells[i],0.,atol=1e-8)
                arm=R@p.rho_vec_list[:,i]
                np.testing.assert_allclose(np.cross(cells[i],x[k:k+3]-x[:3]-arm),0.,atol=1e-8)
            np.testing.assert_allclose(p.mass*(dx[3:6]+[0,0,p.grav]),cells.sum(axis=0)+f,atol=1e-8)
            np.testing.assert_allclose(p.I@dx[10:13],np.cross(p.rho_vec_list.T,cells@R).sum(axis=0)+t,atol=1e-8)
