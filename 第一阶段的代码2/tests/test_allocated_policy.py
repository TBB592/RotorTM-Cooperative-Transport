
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
import numpy as np


@unittest.skipUnless(importlib.util.find_spec('rospy'), '需要WSL ROS环境')
class PolicyIntegrationTests(unittest.TestCase):
    def test_inactive_constraints_preserve_original_commands(self):
        from synchronous_transport import BASE, load_parameters, UpstreamPlant, ControlPolicy
        from figure_eight import HoldReference
        p,u=load_parameters(BASE/'参数设置/论文参考三机科研平台_代理参数/profile.json')
        plant=UpstreamPlant(p,u)
        # Synthetic fixture only; this is not an experimental flight record.
        x=plant.state.copy()
        reference=HoldReference()
        old=ControlPolicy('integral_filtered',p,u)
        new=ControlPolicy('allocated_filtered',p,u)
        from scipy.spatial.transform import Rotation
        transform=Rotation.from_rotvec([.002,-.003,.001])
        states=[x.copy()]
        for i in range(len(u)+1):
            start=13*i
            x[start:start+3]=transform.apply(x[start:start+3])+[.001,-.002,.003]
            x[start+3:start+6]=[.002,-.001,.001]
            x[start+6:start+10]=transform.as_quat()[[3,0,1,2]]
        states.append(x.copy())
        for k,state in enumerate(states):
            a=old.command(state.copy(),reference,k*.01,k)
            b=new.command(state.copy(),reference,k*.01,k)
            self.assertEqual(new.last_allocation['code'],0)
            for actual,expected in zip(b,a):
                np.testing.assert_allclose(actual,expected,atol=1e-9,rtol=1e-9)
