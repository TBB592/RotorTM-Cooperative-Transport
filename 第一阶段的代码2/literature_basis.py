"""Traceable upstream scenarios and parameter audit, not a dynamics model."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
from pathlib import Path
import numpy as np

COMMIT='7c70274c00174708b65cd518267c73d9c5abea99'
BASE=PROJECT_ROOT
SOURCE=BASE/'开源基线'/('RotorTM_'+COMMIT[:12])
SCENARIOS={
 'single_point':dict(n=1,label='原版单机点质量载荷',payload='pointmass_payload.yaml',mechanism='1_robot_point_mass_0-5m.yaml',gains='pointmass_cable_gains.yaml'),
 'dual_bar':dict(n=2,label='原版双机刚性杆载荷',payload='long_bar_wood_payload.yaml',mechanism='2_robots_long_bar_payload_0-5m.yaml',gains='triangular_payload_cooperative_cable_gains.yaml'),
 'triple_rigid':dict(n=3,label='原版三机刚性载荷',payload='triangular_payload.yaml',mechanism='3_robots_triangular_payload_1m.yaml',gains='triangular_payload_cooperative_cable_gains.yaml'),
 'quad_rigid':dict(n=4,label='原版四机箱体载荷（参数需核查）',payload='fedex_box_payload.yaml',mechanism='4_robots_fedex_box_0_5m.yaml',gains='triangular_payload_cooperative_cable_gains.yaml')}


def scenario_spec(key):
    if key not in SCENARIOS:raise ValueError('必须明确选择对照构型，不自动认定最优或最常用')
    return dict(SCENARIOS[key])


def validate_inertia(values):
    I=np.array([[values.get('I'+i+j,0) for j in 'xyz'] for i in 'xyz'],dtype=float)
    if not np.isfinite(I).all() or not np.allclose(I,I.T):raise ValueError('惯量必须有限且对称')
    eig=np.linalg.eigvalsh(I)
    if min(eig)<=0 or 2*max(eig)>sum(eig)+1e-12:raise ValueError('主惯量不符合刚体正定性或三角不等式')
    return I
