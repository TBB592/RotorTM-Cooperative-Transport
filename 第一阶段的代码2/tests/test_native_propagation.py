
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import importlib.util
import unittest
from unittest.mock import patch
import numpy as np

@unittest.skipUnless(importlib.util.find_spec('rospy'),'需要ROS环境')
class NativePropagationTests(unittest.TestCase):
    def create(self):
        from synchronous_transport import BASE,load_parameters,UpstreamPlant
        p,u=load_parameters(BASE/'参数设置/论文参考三机科研平台_代理参数/profile.json')
        return UpstreamPlant(p,u)

    def test_native_solver_and_separate_original_guard_callbacks(self):
        import scipy.integrate
        plant=self.create();native=scipy.integrate.solve_ivp
        with patch.object(scipy.integrate,'solve_ivp',wraps=native) as spy:
            plant.step(0.,.005)
        self.assertGreater(spy.call_count,0,'仍未调用原版solve_ivp')
        call=spy.call_args;self.assertEqual(call.kwargs['method'],'RK23')
        self.assertEqual(call.args[0].__func__,plant.integration.consistent_rhs.__func__)
        events=call.kwargs['events'];self.assertEqual(len(events),3)
        x=plant.state.copy();x[15]-=.00003
        vals=np.array([f(0.,x) for f in events])
        self.assertLess(vals[0],vals[1]);self.assertAlmostEqual(vals[1],vals[2],places=9)
        self.assertAlmostEqual(plant.integration.time,.005,places=12)

    def test_slack_to_taut_completes_whole_requested_interval(self):
        plant=self.create()
        for i in range(3):
            plant.state[13*(i+1)+2]-=.01
            plant.state[13*(i+1)+5]=.5
        plant.step(0.,.04)
        self.assertAlmostEqual(plant.integration.time,.04,places=12)
        self.assertTrue(any(e['类型']=='松紧事件' for e in plant.integration.events))
        self.assertTrue(any(e['类型']=='重张紧冲击' for e in plant.integration.events))
        self.assertTrue(np.isfinite(plant.state).all())
        for i in range(3):
            d=plant.state[13*(i+1):13*(i+1)+3]-plant.state[:3]-plant.model.pl_params.rho_vec_list[:,i]
            self.assertLess(np.linalg.norm(d),1.003)

    def test_no_fake_time_advance_on_solver_failure(self):
        from types import SimpleNamespace
        import scipy.integrate
        plant=self.create();before=plant.state.copy()
        failed=SimpleNamespace(success=False,status=-1,message='injected failure',t=np.array([0]),y=before[:,None])
        with patch.object(scipy.integrate,'solve_ivp',return_value=failed):
            with self.assertRaisesRegex(RuntimeError,'injected failure'):plant.step(0.,.005)
        self.assertEqual(plant.integration.time,0.)
        np.testing.assert_array_equal(plant.state,before)
    def test_mixed_mode_guards_keep_physical_cable_ids(self):
        import scipy.integrate
        plant=self.create();plant.state[28]-=.01
        native=scipy.integrate.solve_ivp;seen=[]
        def capture(*args,**kw):
            seen.append([f(args[1][0],args[2]) for f in kw['events']])
            return native(*args,**kw)
        with patch.object(scipy.integrate,'solve_ivp',side_effect=capture):plant.step(0.,.0001)
        np.testing.assert_allclose(seen[0],[.0001,-.01,.0001],atol=1e-10)

    def test_taut_to_slack_is_recorded(self):
        plant=self.create()
        for i in range(3):plant.state[13*(i+1)+5]=-.1
        plant.step(0.,.01)
        events=[e for e in plant.integration.events if e['类型']=='松紧事件']
        self.assertTrue(events)
        self.assertTrue(any(sum(e['切换后松索'])>sum(e['切换前松索']) for e in events))

    def test_solver_rhs_does_not_depend_on_previous_cached_acceleration(self):
        import scipy.integrate
        plant=self.create();native=scipy.integrate.solve_ivp;functions=[]
        def capture(*args,**kwargs):
            functions.append(args[0]);return native(*args,**kwargs)
        with patch.object(scipy.integrate,'solve_ivp',side_effect=capture):plant.step(0.,.005)
        rhs=functions[0];x=plant.state.copy();plant.model.uav_F+=np.array([.3,-.15,.2])
        plant.model.pl_accel=np.array([2.,-1.,.5]);plant.model.pl_ang_accel=np.array([.3,.2,-.1])
        first=rhs(.005,x);second=rhs(.005,x)
        np.testing.assert_allclose(first,second,rtol=1e-12,atol=1e-12)
