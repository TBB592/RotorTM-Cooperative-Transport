
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from pathlib import Path
from datetime import datetime,timezone,timedelta

def group_path(base,kind):
    first=str(kind).split('/')[0]
    if first.startswith(('00_','01_','02_','03_','04_','05_','90_')):return Path(base)/kind
    if first.startswith('箱体'):category='01_箱体研究'
    elif first=='同步交互运输':category='02_交互运行'
    elif first.startswith(('控制','约束','耦合','误差')):category='03_算法对照'
    elif first.startswith(('原生','路径')):category='04_模型与规划验证'
    elif first=='初始参数':category='00_参数快照'
    elif first in ['历史实验','圆周运输','参数变化实验']:category='90_历史实验'
    else:category='05_其他实验'
    return Path(base)/category/kind

def new_run_directory(base,kind,*,publish=True):
    parent=group_path(base,kind)
    parent.mkdir(parents=True,exist_ok=True)
    now=datetime.now(timezone(timedelta(hours=8))).strftime('%Y年%m月%d日_%H时%M分%S秒')
    number=1
    while True:
        candidate=parent/('第%04d次_%s'%(number,now))
        # Numbering remains stable even when several runs start within one second.
        if any(parent.glob('第%04d次_*'%number)):
            number+=1;continue
        try:
            candidate.mkdir()
            if publish:
                from simple_results import publish_safely
                publish_safely(candidate)
            return candidate
        except FileExistsError:number+=1
