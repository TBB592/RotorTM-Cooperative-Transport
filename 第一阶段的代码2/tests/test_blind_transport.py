import json
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import project_paths
from axial_cells import AxialCells,TensionPacket
from blind_transport import Observer,Route,Team
from mountain_profile import independent_parameters
from mountain_mission import make_mountain_mission

D=ROOT/'参数设置'
CASE=json.loads((D/'未知扰动静风.json').read_text(encoding='utf8'))
PROFILE=D/CASE['重载基准']


def hover(p):
    x=np.zeros((4,13))
    x[:,6]=1.
    x[1:,:3]=p.rho_vec_list.T+[0,0,5.]
    return x


class BlindTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p,cls.u=independent_parameters(PROFILE)

    def test_packet_only_scalar_and_no_future(self):
        with self.assertRaises(ValueError):
            TensionPacket(.01,0.,np.ones(3),np.ones(3))
        with self.assertRaises(ValueError):
            TensionPacket(0.,0.,np.ones((3,3)),np.ones(3))
        packet=TensionPacket(0.,0.,np.ones(3),np.ones(3))
        self.assertFalse(hasattr(packet,'forces'))
        with self.assertRaises(ValueError):
            packet.tension[0]=0.

    def test_drop_bias_delay_and_failure(self):
        settings=dict(CASE['标量测力'],噪声_牛=0.,偏置_牛=[1.,2.,3.],失效区间=[[2,.01,.02]])
        cells=AxialCells(settings,33)
        def sample(k):
            return cells.sample(k*.01,np.tile([2,0,40.],(3,1)),np.tile([0.,0.,1.],(3,1)),[True]*3)
        self.assertTrue(all(sample(i) is None for i in range(4)))
        p=sample(4)
        self.assertEqual((p.source_time,p.received_time),(0.,.04))
        np.testing.assert_equal(p.tension,[41,42,43])
        np.testing.assert_equal(sample(5).valid,[True,False,True])
        cells=AxialCells(dict(settings,丢包率=1.,时延_秒=0.),33)
        self.assertFalse(sample(0).valid.any())

    def test_impulse_windows_direction_and_loss(self):
        x=hover(self.p)
        for window in (.1,.2,.4):
            o=Observer(self.p,window)
            for k in range(60):
                t=k*.01
                x[:,4]=t
                f=TensionPacket(t,t+.04,np.full(3,9.81*15),[True]*3)
                o.observe(t+.04,t,x,f)
            np.testing.assert_allclose(o.raw,[0.,45.,0.],atol=1e-8)
            np.testing.assert_allclose(o.direction,np.tile([0,0,1.],(3,1)))
            self.assertGreater(o.extra[1],10.)
            for k in range(60,96):
                o.observe(k*.01+.04,k*.01,x,None)
            self.assertEqual(len(o.history),0)
            np.testing.assert_allclose(o.extra,0.,atol=1e-9)

    def test_pose_alignment_with_slower_force_bus(self):
        x=hover(self.p)
        o=Observer(self.p,.2)
        for k in range(40):
            t=k*.01
            x[:,3]=t
            f=None if k<4 else TensionPacket((k-4)*.01,t+.04,np.full(3,9.81*15),[True]*3)
            o.observe(t+.04,t,x,f)
        self.assertAlmostEqual(o.source,.35)
        self.assertAlmostEqual(o.history[-1][0][0],.35)
        np.testing.assert_allclose(o.raw,[45,0,0],atol=1e-8)

    def test_route_is_weather_independent(self):
        cfg=json.loads((D/'运输任务/山地圆柱运输任务.json').read_text(encoding='utf8'))
        a=Route(make_mountain_mission(cfg)[0],201.)
        cfg['廊道扰动']['随机阵风']['种子']=12
        cfg['廊道扰动']['区域_米'][0][0]-=15
        b=Route(make_mountain_mission(cfg)[0],201.)
        np.testing.assert_array_equal(a.path.c,b.path.c)
        self.assertFalse(hasattr(a,'source'))
        for k in range(24000):
            a.advance(.01*k,.38 if 5000<k<6300 else 1.)
            if a.progress>=a.duration:
                break
        self.assertEqual(a.progress,201.)
        self.assertGreater(k,20100)
        self.assertTrue(np.all(a.bounds<=[9.,2.,2.]))

    def test_rotation_of_payload_attachment(self):
        o=Observer(self.p,.2)
        x=hover(self.p)
        x[0,6:10]=[0.,0.,0.,1.]
        x[1:,:2]*=-1
        o.observe(0.,0.,x,TensionPacket(0.,0.,np.ones(3),[True]*3))
        np.testing.assert_allclose(o.direction,np.tile([0,0,1.],(3,1)))

    def test_raw_thrust_responds_to_one_scalar(self):
        try:
            import geometry_msgs
        except ImportError:
            self.skipTest('requires ROS')
        from synchronous_transport import UpstreamPlant,ControlPolicy,load_parameters
        p,u=load_parameters(PROFILE)
        plant=UpstreamPlant(p,u)
        def command(bias,channel=0):
            path=Route(SimpleNamespace(duration=1.,motion_duration=1.,sample=lambda t:(np.zeros(3),)),1.)
            team=Team(path,p,u,CASE['未知扰动控制'])
            policy=ControlPolicy('spread_integral',p,u,delayed=True,local_imu=True)
            policy.preview=team
            policy.structure=.8
            packet=TensionPacket(0.,.04,np.linalg.norm(team.static,axis=1)+np.eye(3)[channel]*bias,[True]*3)
            team.obs.observe(.04,0.,plant.state.copy(),packet)
            raw,m=policy.command(plant.state.copy(),path,0.,4,packet)
            self.assertLessEqual(np.linalg.norm(team.last-team.static,axis=1).max(),.250001)
            return raw
        base=command(0.)
        for i in range(3):
            high,low=command(4.,i),command(-4.,i)
            self.assertLess(high[i],base[i]-.01)
            self.assertGreater(low[i],base[i]+.01)
            print('绳号',i+1,'拉力正负4牛引起的同机请求增量',high[i]-base[i],low[i]-base[i])

    def test_cartesian_is_explicit_opt_in(self):
        from three_axis_proxy import CartesianProxy
        from force_measurements import ForcePacket
        queue=CartesianProxy(dict(CASE['标量测力'],时延_秒=.02))
        x=hover(self.p)
        a=Observer(self.p,.1)
        b=Observer(self.p,.1,cartesian=True)
        for k in range(20):
            t=k*.01
            packet=queue.push(ForcePacket(t,np.tile([5.,0.,147.15],(3,1)),[True]*3),t)
            if packet is not None:
                a.observe(t,packet.source_time,x,packet)
                b.observe(t,packet.source_time,x,packet)
        self.assertAlmostEqual(a.raw[0],0.)
        self.assertAlmostEqual(b.raw[0],-15.)

    def test_slew_decay_and_actuator_guard(self):
        path=Route(SimpleNamespace(duration=1.,motion_duration=1.,sample=lambda t:(np.zeros(3),)),1.)
        team=Team(path,self.p,self.u,CASE['未知扰动控制'])
        team.obs.extra=np.array([0.,80.,0.])
        team.obs.valid=np.ones(3,bool)
        team.obs.difference[:]=0.
        team.obs.tension=np.linalg.norm(team.static,axis=1)
        team.obs.status='有效'
        team.obs.raw=team.obs.drag=np.zeros(3)
        team.obs.source=team.obs.received=0.
        team.record(0.,np.full(3,810.),np.zeros((3,3)),.002)
        self.assertLess(team.goal,.6)
        team.obs.extra[:]=0.
        for k in range(1100):
            team.record(k*.01,np.full(3,810.),np.zeros((3,3)),.002)
        self.assertGreater(team.goal,.99)
        with self.assertRaises(RuntimeError):
            team.record(12.,np.full(3,940.),np.zeros((3,3)),.002)
        with self.assertRaises(RuntimeError):
            team.record(12.,np.full(3,810.),team.mlimits*1.001,.002)

    def test_pairs_keep_failures_and_do_not_change_nominal_parameters(self):
        from blind_pairs import configuration,statistics
        result=statistics([{'通过':False},{'通过':True,'位置峰值_米':.24}])
        self.assertEqual(result['成功率'],.5)
        self.assertLess(result['精确区间下限'],.5)
        self.assertGreater(result['精确区间上限'],.5)
        with self.assertRaises(ValueError):
            configuration('风廊','F')
        f=configuration('误报','F',duration=201.7,power=.9,single=2)
        self.assertEqual(f['未知扰动控制']['参考秒'],201.7)
        self.assertEqual(f['执行器']['可用推力比例'],[1.,.9,1.])
        self.assertEqual(f['重载基准'],CASE['重载基准'])
        self.assertNotIn('未知扰动控制',configuration('误报','B'))

    def test_timing_and_invalid_measurement_cannot_advance_observer(self):
        x=hover(self.p)
        o=Observer(self.p,.2)
        packet=TensionPacket(.04,.08,np.full(3,150.),[True]*3)
        o.observe(.04,.04,x,packet)
        self.assertFalse(o.valid.any())
        o.observe(.08,.04,x,packet)
        self.assertTrue(o.valid.all())
        o.observe(.09,.04,x,packet)
        self.assertFalse(o.valid.any())
        self.assertFalse(o.history)
