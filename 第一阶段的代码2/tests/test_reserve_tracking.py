"""Regression tests for the opt-in constrained control and matched trials."""
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import project_paths
from mountain_profile import independent_parameters
from blind_transport import Team,Route
from reserve_trials import spec


class ReserveTests(unittest.TestCase):
    def setUp(self):
        cfg=spec('联合1').case_config
        p,u=independent_parameters(ROOT/'参数设置'/cfg['重载基准'])
        mission=SimpleNamespace(duration=1.,motion_duration=1.,sample=lambda t:(np.zeros(3),))
        team=self.team=Team(Route(mission,1.),p,u,cfg['未知扰动控制'])
        self.z=np.tile([0.,0.,1.],(3,1))
        self.q=team.static/np.linalg.norm(team.static,axis=1)[:,None]
        o=team.obs
        o.status='有效'
        o.extra[:]=[10.,30.,0.]
        o.valid[:]=True
        o.tension[:]=160.
        o.source=o.received=0.
        o.raw=o.drag=np.zeros(3)
        r=self.r=team.tracker
        r.time=0.
        r.q=self.q
        r.body=self.z
        r.axial=np.array([630.,1100.,800.])
        r.roll=r.spin=r.residual=np.zeros(3)
        r.rot=np.eye(3)
        r.obs=o
        r.limits=team.limits

    def test_pairing_preserves_plant_and_weather(self):
        cases=[spec(k) for k in ('联合1','仅分配1','仅调速1','分向1')]
        gates=[c.case_config.pop('未知扰动控制') for c in cases]
        self.assertEqual(gates[0].pop('余量控制'),gates[1].pop('余量控制'))
        self.assertEqual(gates[0].pop('协同调速'),gates[2].pop('协同调速'))
        for cfg,gate in zip(cases,gates):
            self.assertEqual(cfg.case_config,cases[0].case_config)
            self.assertEqual(gate,gates[0])
            self.assertEqual((cfg.seed,cfg.wind_seed),(6100,7241))
        self.assertEqual(spec('联合4').seed,6103)

    def test_small_pull_reduces_increment(self):
        base=np.full(3,800.)
        big=self.r.apply(base)-base
        self.assertGreater(np.max(abs(big)),60.)
        self.r.obs.tension[:]=.55
        small=self.r.apply(base)-base
        self.assertLess(np.max(abs(small)),np.max(abs(big)))
        self.assertGreaterEqual(min(self.r.obs.tension+self.r.rows[-1][9:12]),.525-1.e-8)

    def test_directional_reserve_and_loss_decay(self):
        base=np.array([800.,918.,800.])
        applied=self.r.apply(base)
        self.assertLessEqual(applied[1],.99*self.team.limits[1]+1e-10)
        self.assertGreater(applied[1],base[1])
        np.testing.assert_allclose(applied-base,self.r.rows[-1][6:9])
        self.r.obs.status='测力无效'
        before=applied-base
        for _ in range(55):
            now=self.r.apply(base)-base
            self.assertTrue((abs(now)<=abs(before)+1e-9).all())
            self.assertLessEqual(np.max(abs(now-before)),2.40000001)
            before=now
        np.testing.assert_allclose(now,0.)

    def test_no_extra_steering_in_calm(self):
        self.r.obs.extra.fill(0.)
        base=np.full(3,800.)
        np.testing.assert_equal(self.r.apply(base),base)
        self.assertEqual(self.r.gain.shape,(9,36))
        self.assertTrue(np.isfinite(self.r.gain).all())

    def test_horizontal_slew_separates_axial_and_lateral(self):
        t=self.team
        t.route.ref=(np.zeros(3),np.array([1.,0.,.5]),np.zeros(3),np.zeros(3))
        t.obs.extra[:]=[20.,20.,0.]
        t.mu(0.)
        np.testing.assert_allclose(t.steer[:2],20.*(1.-np.exp(-.01/np.array([2.6,.65]))))
        t.obs.status='窗口积累'
        old=t.steer.copy()
        t.mu(.01)
        np.testing.assert_allclose(t.steer,old*np.exp(-.01/.65))

    def test_attitude_backtrack_stays_in_segment(self):
        r=self.r
        r.cfg['力矩预算比例']=.93
        qd={i:dict(rot=np.eye(3),omega=np.zeros((3,1))) for i in range(3)}
        previous=np.tile([33.,0.,800.],(3,1))
        desired=previous.copy()
        desired[0,0]+=3.
        out=r.attitude_budget(desired,previous,qd,self.team.mlimits)
        self.assertGreater(r.before[0],.93)
        self.assertLessEqual(r.predicted[0],.93)
        self.assertGreater(out[0,0],previous[0,0])
        self.assertLess(out[0,0],desired[0,0])
        np.testing.assert_array_equal(out[1:],desired[1:])

    def test_all_rechecks_use_identical_controller(self):
        a=spec('复验1')
        for name in ('复验2','复验3','复验4','复验静风'):
            self.assertEqual(a.case_config['未知扰动控制'],spec(name).case_config['未知扰动控制'])
        self.assertEqual(a.case_config['未知扰动控制']['版本'],8)

    def test_geometric_moment_matches_native_rotortm(self):
        try:
            import geometry_msgs
        except ImportError:
            self.skipTest('requires ROS')
        from synchronous_transport import load_parameters
        from rotor_tm_control.controller import controller
        from research_experiment import configure_bandwidth
        from scipy.spatial.transform import Rotation
        cfg=spec('复验1').case_config
        p,u=load_parameters(ROOT/'参数设置'/cfg['重载基准'])
        configure_bandwidth(u,cfg['控制带宽'])
        self.r.cfg['力矩预算比例']=.93
        native=controller()
        rng=np.random.default_rng(621)
        for _ in range(15):
            qd={i:dict(rot=Rotation.from_rotvec(rng.normal(0,.02,3)).as_matrix(),
                       omega=rng.normal(0,.04,(3,1)),omega_des=np.zeros((3,1))) for i in range(3)}
            f=np.tile([0.,0.,800.],(3,1))+rng.normal(0,18.,(3,3))
            out=self.r.attitude_budget(f,f*.98,qd,self.team.mlimits)
            for i,request in enumerate(out):
                z=request/np.linalg.norm(request)
                x=np.cross([0.,1.,0.],z)
                x/=np.linalg.norm(x)
                qd[i]['rot_des']=np.column_stack((x,np.cross(z,x),z))
                M=native.quadrotor_attitude_controller(qd[i],u[i])
                self.assertAlmostEqual(self.r.predicted[i],np.max(abs(M.ravel())/self.team.mlimits[i]),places=9)

    def test_progress_uses_reserve_and_tension(self):
        t=self.team
        t.obs.extra[:]=[5.,0.,0.]
        def step(force):
            t.risk=0.
            t.record(1.,np.full(3,force),np.zeros((3,3)),.001)
            return t.goal
        healthy=step(805.)
        self.assertLess(step(900.),healthy)
        t.obs.tension[1]+=68.
        self.assertAlmostEqual(step(805.),.19)
        with self.assertRaises(RuntimeError):
            step(940.)


if __name__=='__main__':
    unittest.main()
