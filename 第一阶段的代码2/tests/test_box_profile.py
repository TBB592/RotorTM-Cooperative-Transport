
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import unittest
import tempfile
from pathlib import Path
import numpy as np
from box_profile import rigid_box, build
from profile_selection import selected_profile, apply_capacity, recorded_thrust_limit, profile_pair

class BoxTests(unittest.TestCase):
    def test_recorded_capacity_uses_snapshot_not_current_configuration(self):
        model={'num_props':4,'motor_coefficients':5.55e-8,'max_rpm':7500}
        self.assertAlmostEqual(recorded_thrust_limit({},model),12.4875)
        saved={'参数组':{'能力接口':{'类型':'论文总推力','每机最大总推力_牛':20}}}
        self.assertEqual(recorded_thrust_limit(saved,model),20)

    def test_true_and_estimated_profiles_are_separate(self):
        from literature_basis import BASE
        legacy='参数设置/论文参考三机科研平台_代理参数/profile.json'
        box='参数设置/三机刚性箱体_论文总能力/profile.json'
        true,estimated=profile_pair({'参数配置':legacy,'真实参数配置':box})
        self.assertEqual(true,BASE/box)
        self.assertEqual(estimated,BASE/legacy)
        true,estimated=profile_pair({'参数配置':legacy})
        self.assertEqual(true,estimated)

    def test_nominal_box(self):
        m,c,I,anchors=rigid_box()
        self.assertAlmostEqual(m,1.4)
        np.testing.assert_allclose(c,0)
        np.testing.assert_allclose(np.diag(I),[.0396666666667,.0525,.0711666666667])
        np.testing.assert_allclose(anchors[:,2],.15)
    def test_ballast_parallel_axis_and_anchors(self):
        m,c,I,a=rigid_box(ballast_mass=.2,ballast_position=[.15,0,0])
        self.assertAlmostEqual(m,1.6)
        np.testing.assert_allclose(c,[.01875,0,0])
        self.assertAlmostEqual(I[1,1],.0525+1.4*.01875**2+.2*(.15-.01875)**2)
        np.testing.assert_allclose(a[0],[.20785-.01875,0,.15])
    def test_invalid_physical_parameters(self):
        for kw in [dict(mass=-1),dict(size=[0,.5,.3]),dict(ballast_mass=-.1),dict(ballast_position=[1,0,0])]:
            with self.assertRaises(ValueError):rigid_box(**kw)
    def test_build_produces_complete_external_parameters(self):
        import json,yaml
        with tempfile.TemporaryDirectory() as tmp:
            p=build(Path(tmp))
            spec=json.loads(p.read_text(encoding='utf-8'))
            self.assertEqual(spec['能力接口']['类型'],'论文总推力')
            u=yaml.safe_load((p.parent/'research600.yaml').read_text())
            self.assertEqual(u['motor_coefficients'],5.55e-8)
            self.assertEqual(u['max_rpm'],7500)
            self.assertEqual(spec['能力接口']['每机最大总推力_牛'],20.)
            self.assertTrue((p.parent/'payload.stl').exists())
            self.assertEqual(selected_profile({'参数配置':str(p)}),p)
    def test_aggregate_capacity_does_not_invent_motor_coefficients(self):
        from types import SimpleNamespace
        u=[SimpleNamespace(maxF=12.4875,motor_coefficients=5.55e-8)]
        apply_capacity({'能力接口':{'类型':'论文总推力','每机最大总推力_牛':20}},u)
        self.assertEqual(u[0].maxF,20)
        self.assertEqual(u[0].motor_coefficients,5.55e-8)

if __name__=='__main__':unittest.main()

class CascadeProfileTests(unittest.TestCase):
    def test_reproducible_cascade_profile_keeps_physics(self):
        from box_profile import build_cascade_profile
        import json,yaml
        with tempfile.TemporaryDirectory() as tmp:
            p=build_cascade_profile(Path(tmp))
            spec=json.loads(p.read_text(encoding='utf-8'))
            self.assertEqual(spec['级联设计']['外环角频率_弧度每秒'],1.)
            payload=yaml.safe_load((p.parent/'payload.yaml').read_text())
            gains=yaml.safe_load((p.parent/'payload_gains.yaml').read_text())
            self.assertEqual(payload['mass'],1.4)
            self.assertAlmostEqual(gains['rot']['z'],payload['inertia']['Izz'])
            self.assertEqual(spec['能力接口']['每机最大总推力_牛'],20.)
