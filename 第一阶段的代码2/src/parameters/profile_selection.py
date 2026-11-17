"""One explicit profile/capacity boundary shared by live and headless runs."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import json
from pathlib import Path
import numpy as np
from literature_basis import BASE

LEGACY='参数设置/论文参考三机科研平台_代理参数/profile.json'

def selected_profile(settings=None,override=None):
    if settings is None:settings=json.loads((BASE/'参数设置/当前控制实验.json').read_text(encoding='utf-8'))
    path=Path(override or settings.get('参数配置',LEGACY))
    if not path.is_absolute():path=BASE/path
    if not path.is_file():raise FileNotFoundError('参数配置不存在：'+str(path))
    return path

def apply_capacity(spec,vehicles):
    capability=spec.get('能力接口',{})
    if capability.get('类型') in ['论文总推力','研究运行预算']:
        limit=float(capability['每机最大总推力_牛'])
        if not np.isfinite(limit) or limit<=0:raise ValueError('总推力上限无效')
        for u in vehicles:u.maxF=limit
    elif capability.get('类型') not in [None,'上游旋翼代理']:raise ValueError('未知能力接口，拒绝静默处理')
    return vehicles


def recorded_thrust_limit(config,model):
    """Use only the immutable per-run snapshot, never today's current profile."""
    capability=config.get('真实参数组',config.get('参数组',{})).get('能力接口',{})
    if capability.get('类型') in ['论文总推力','研究运行预算']:
        value=float(capability['每机最大总推力_牛'])
        if not np.isfinite(value) or value<=0:raise ValueError('保存的推力能力无效')
        return value
    return model['num_props']*model['motor_coefficients']*model['max_rpm']**2 if model else None


def profile_pair(settings=None,estimated=None,truth=None):
    if settings is None:settings=json.loads((BASE/'参数设置/当前控制实验.json').read_text(encoding='utf-8'))
    controller=selected_profile(settings,estimated)
    physical=truth or settings.get('真实参数配置')
    return (selected_profile(settings,physical) if physical else controller),controller
