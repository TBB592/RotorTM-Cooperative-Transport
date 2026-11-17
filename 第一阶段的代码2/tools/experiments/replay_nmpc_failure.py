"""Re-solve an archived optimization input; reconstructed history is not flight data."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import json,sys
from pathlib import Path
import numpy as np
from synchronous_transport import BASE,load_parameters
from coupled_nmpc import CoupledNMPC
folder=Path(sys.argv[1]);c=json.loads((folder/'NMPC失败现场.json').read_text(encoding='utf-8'))
p,u=load_parameters(BASE/'参数设置/论文参考三机科研平台_代理参数/profile.json')
curvature=sys.argv[2] if len(sys.argv)>2 else "exact"
s=CoupledNMPC(p,u,jit=False,curvature=curvature)
history=np.load(folder/'NMPC完整预测计划.npz')
X=history['预测状态'][-1];U=history['预测世界合力'][-1]
s.last={'states':X,'inputs':U,'forces':U[:,0].reshape(-1,3)}
try:
    r=s.solve_state(np.array(c['预测初始状态']),np.array(c['参考位置速度加速度']),c['任务时间_秒'])
    result={'收敛':True,'迭代次数':r['iterations'],'约束越界':r['violation'],'耗时_秒':r['seconds']}
except Exception:
    result=s.last_failure
(folder/('优化问题独立复现_'+curvature+'.json')).write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(result,ensure_ascii=False))
