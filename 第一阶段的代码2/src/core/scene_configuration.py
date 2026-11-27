"""Preserve the same parameter and experiment selection for headless validation."""
from pathlib import Path
from types import SimpleNamespace

def headless_arguments(settings,task,base):
 base=Path(base)
 def resolve(path):
  p=Path(path);return str(p if p.is_absolute() else base/p)
 profile=resolve(settings.get('参数配置','参数设置/论文参考三机科研平台_代理参数/profile.json'));truth=resolve(settings['真实参数配置']) if settings.get('真实参数配置') else profile
 missions={'山地圆柱':'mountain','三维廊道':'corridor','已知障碍规划':'planned','八字':'eight'}
 return SimpleNamespace(controller=settings['控制器'],condition=settings['非理想条件'],seed=settings['随机种子'],dt=settings['物理积分步_秒'],laps=task['完整八字圈数'],mission=missions[settings['任务类型']],profile=profile,plant_profile=truth,experiment=resolve(settings['研究实验配置']) if settings.get('研究实验配置') else None,output_kind='同步入口无界面验收')
