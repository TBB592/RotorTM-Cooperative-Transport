
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import json
import numpy as np
from synchronous_transport import *
p,u=load_parameters(BASE/'参数设置/三机刚性箱体_论文总能力/profile.json')
a=UpstreamPlant(p,u);x=a.state.copy();a.model.uav_F+=np.array([.3,-.15,.2])
a.model.pl_accel=np.array([2.,-1.,.5]);a.model.pl_ang_accel=np.array([.3,.2,-.1])
d1=a.derivative(0,x);d2=a.derivative(0,x);d3=a.derivative(0,x)
r={'同一状态输入首次与第二次导数差':float(np.linalg.norm(d1-d2)),'第二次与第三次导数差':float(np.linalg.norm(d2-d3)),'载荷导数差':float(np.linalg.norm(d1[:13]-d2[:13])),'各机加速度差':[(d1[13*(i+1)+3:13*(i+1)+6]-d2[13*(i+1)+3:13*(i+1)+6]).tolist() for i in range(3)]}
print(json.dumps(r,ensure_ascii=False))
