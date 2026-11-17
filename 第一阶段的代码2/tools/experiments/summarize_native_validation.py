
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
from pathlib import Path
import json,hashlib,csv
import numpy as np
from literature_basis import BASE
from upstream_analysis import analyze
from uav_data_report import export_uav_report,register_plot_font
from error_analysis import export_error_report
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
font=Path('/mnt/c/Windows/Fonts/msyh.ttc');register_plot_font(font_manager,font)
plt.rcParams.update({'font.family':font_manager.FontProperties(fname=str(font)).get_name(),'axes.unicode_minus':False})
root=group_path(BASE.parent/'数据','原生积分恢复验证_20261109');records=[]
for out in sorted(root.glob('第*次_*')):
    file=out/'中文采样数据.csv'
    if not (out/'结果摘要.json').exists():continue
    digest=hashlib.sha256(file.read_bytes()).hexdigest()
    analyze(out);export_uav_report(out);export_error_report(out)
    with (out/'原生物理状态.csv').open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
    t=np.array([float(r['任务时间_秒']) for r in rows]);mask=t>=0
    fig,axes=plt.subplots(2,1,figsize=(10,6),sharex=True)
    for i in [1,2,3]:
        v=np.array([(1. if r['无人机%d绳索松弛'%i]=='True' else 0. if r['无人机%d绳索松弛'%i]=='False' else float(r['无人机%d绳索松弛'%i])) for r in rows]);axes[0].step(t[mask],v[mask],where='post',label='绳%d'%i)
    meta=json.loads((out/'原生物理推进记录.json').read_text(encoding='utf-8'))
    offset=float(next(r['物理时间_秒'] for r in rows if float(r['任务时间_秒'])>=0))
    for e in meta['事件']:
        if e['类型']=='松紧事件':axes[1].scatter([e['物理时间_秒']-offset]*len(e['机号']),e['机号'],s=8)
    axes[0].set(ylabel='松索状态 1松 0紧',title='20Hz状态与连续求解事件分开：短事件可能不在采样点显现');axes[0].legend()
    axes[1].set(xlabel='任务时间（秒）',ylabel='事件对应机号',yticks=[1,2,3]);
    for ax in axes:ax.grid(alpha=.25)
    fig.tight_layout();fig.savefig(out/'原生松紧事件时序.png',dpi=140);plt.close(fig)
    assert hashlib.sha256(file.read_bytes()).hexdigest()==digest
    result=json.loads((out/'结果摘要.json').read_text(encoding='utf-8'))
    records.append({'目录':str(out),'结果':result,'CSV_SHA256':digest,'图片数':len(list(out.glob('*.png'))),'事件数':sum(e['类型']=='松紧事件' for e in meta['事件'])})
    (out/'原生推进图表说明.md').write_text('# 原生推进补充解释\n\n原生松紧事件时序图上方是20Hz采样状态，下方是求解器实际定位的事件时刻；很短的切换可能在上图看不到。几何事件不等于已经证明真实物理松绳；原版阈值和数值漂移都需考虑。\n\n本次控制器未更换；原生积分数值完成不等于满足始终张紧验收，也没有证明松绳恢复控制。原始CSV未改。',encoding='utf-8')
(root/'本批真实实验索引.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(records,ensure_ascii=False),flush=True)
