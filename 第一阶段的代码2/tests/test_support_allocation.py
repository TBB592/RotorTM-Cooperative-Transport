"""E15 regression checks. Hidden degradation is exclusively a plant setting."""
from pathlib import Path
import sys, json, unittest
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import project_paths
from mountain_profile import independent_parameters
from support_team import SupportTeam
from support_clock import SupportClock
from support_core import core,initial
from axial_cells import TensionPacket
from mountain_mission import make_mountain_mission


class BlindSupportTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        data=ROOT/'参数设置'
        cfg=json.loads((data/'未知扰动静风.json').read_text(encoding='utf8'))
        p,u=independent_parameters(data/cfg['重载基准'])
        cls.ctrl=SupportTeam(None,p,u,{})
        cls.rho=cls.ctrl.rho
        cls.data=data

    def test_budget_including_prewarm(self):
        c=self.ctrl
        self.assertAlmostEqual(c.cap,792.1)
        R=np.repeat(np.eye(3)[None],4,axis=0)
        v=np.zeros((8,3))
        x=np.zeros((4,3))
        x[1:]=self.rho+[0,0,5]
        gen=np.random.default_rng(14)
        for k in range(200):
            ref=np.zeros(9)
            ref[2]=gen.uniform(-.23,.23)
            R[1:,2,2]=gen.uniform(.985,1.,3)
            R[1:,0,0]=R[1:,2,2]
            R[1:,0,2]=np.sqrt(1-R[1:,2,2]**2)
            R[1:,2,0]=-R[1:,0,2]
            v[4]=gen.normal(0,.2,3)
            U,_,_,common,gap,_=core(x,v,R,self.rho,np.full(3,147.15),ref,
                                      initial(self.rho),c.K,c.plane,c.opts,c.cap)
            self.assertTrue(np.all((U>0)&(U<=c.cap+1e-8)))
            self.assertAlmostEqual(U@R[1:,2,2],common*3+min(0.,gap),places=7)

    def test_tension_affects_final_command(self):
        c=self.ctrl
        x=np.zeros((4,3))
        x[1:]=self.rho+[0,0,5]
        R=np.repeat(np.eye(3)[None],4,axis=0)
        def evaluate(load):
            return core(x,np.zeros((8,3)),R,self.rho,np.array([load,147.,147.]),
                        np.zeros(9),initial(self.rho),c.K,c.plane,c.opts,c.cap)[0]
        self.assertGreater((evaluate(170.)-evaluate(147.)).max(),1e-4)

    def test_reject_future_and_stale(self):
        for ts in [(.07,.12),(.04,.10)]:
            with self.assertRaises(ValueError):
                self.ctrl.observe(.1,.06,None,TensionPacket(*ts,np.ones(3),np.ones(3,bool)))
        with self.assertRaises(ValueError):
            self.ctrl.observe(.1,.06,None,None)

    def test_route_does_not_encode_weather(self):
        cfg=json.loads((self.data/'运输任务/山地圆柱运输任务.json').read_text(encoding='utf8'))
        first=SupportClock(make_mountain_mission(cfg)[0],201.)
        cfg['廊道扰动']['随机阵风']['种子']=6106
        cfg['廊道扰动']['区域_米'][0][0]+=9.
        other=SupportClock(make_mountain_mission(cfg)[0],201.)
        np.testing.assert_array_equal(first.mapping.c,other.mapping.c)
        np.testing.assert_array_equal(first.path.c,other.path.c)
        self.assertLess(first.end,300.)
        first.advance(.01,.68)
        self.assertLess(first.rate,1.)

if __name__=='__main__':unittest.main()
