import json
import sys
import unittest
from pathlib import Path

import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import project_paths
from mountain_profile import independent_parameters
from mountain_mission import make_mountain_mission
from wind_preview import WindPreview
from constrained_allocation import wrench_matrix


class PreviewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        d=ROOT/'参数设置'
        case=json.loads((d/'风区预瞄候选.json').read_text(encoding='utf8'))
        mission,env=make_mountain_mission(json.loads((d/'运输任务/山地圆柱运输任务.json').read_text(encoding='utf8')))
        cls.p,u=independent_parameters(d/case["重载基准"])
        zone={k:env.config["廊道扰动"][k] for k in ("区域_米","过渡距离_米")}
        cls.plan=WindPreview(mission,zone,cls.p,u,case["风区预瞄"])
        cls.old=mission

    def test_no_gust_generator_required_and_endpoints_unchanged(self):
        self.assertGreater(self.plan.duration,self.old.duration)
        np.testing.assert_allclose(self.plan.sample(0.)[0],self.old.sample(0.)[0])
        np.testing.assert_allclose(self.plan.sample(self.plan.duration)[0],self.old.sample(self.old.duration)[0],atol=1.e-10)
        self.assertTrue(np.all(np.asarray(self.plan.bounds)<=[9,2,2]))
        self.assertLess(self.plan.max_rate,25.)

    def test_bounded_shared_feedback_uses_horizontal_error(self):
        from types import SimpleNamespace
        request=SimpleNamespace(feedback=dict(位置增益=1.25,速度增益=1.25,上限_米每二次方秒=.8))
        pl=dict(pos_des=np.array([4.,3.,7.]),pos=np.zeros(3),vel_des=np.zeros(3),vel=np.zeros(3))
        a=WindPreview.shared_acceleration(request,pl)
        np.testing.assert_allclose(a,[.64,.48,0.])
        pl['pos']=pl['pos_des']
        np.testing.assert_array_equal(WindPreview.shared_acceleration(request,pl),0.)

    def test_cable_geometry_and_moment_balance(self):
        t=np.linspace(0,self.plan.duration,700)
        mu=self.plan.mu(t)
        r=self.plan.offsets(t)-self.p.rho_vec_list.T
        self.assertGreater(mu[:,:,2].min(),0)
        np.testing.assert_allclose(np.linalg.norm(r,axis=2),5,atol=1.e-5)
        matrix=wrench_matrix(np.eye(3),self.p.rho_vec_list)
        np.testing.assert_allclose(mu.reshape(len(t),9)@matrix[3:].T,0.,atol=1.e-6)
