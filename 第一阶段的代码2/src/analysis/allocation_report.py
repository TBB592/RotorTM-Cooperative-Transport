"""Read recorded allocator diagnostics; never modify flight samples."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import csv,json
from pathlib import Path
import numpy as np


def export_allocation_report(folder):
    folder=Path(folder);source=folder/'分配可行性.csv'
    if not source.exists():return None
    with source.open(encoding='utf-8-sig',newline='') as f:
        rows=list(csv.DictReader(f))
    if not rows:return None
    d={k:np.asarray([float(r[k]) for r in rows]) for k in rows[0]}
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    fonts={f.name for f in font_manager.fontManager.ttflist}
    plt.rcParams['font.sans-serif']=[s for s in ['Noto Sans CJK SC','Microsoft YaHei','SimHei','DejaVu Sans'] if s in fonts]
    plt.rcParams['axes.unicode_minus']=False
    t=d['任务时间_秒'];mode=d['求解模式码_0解析1精确QP2软QP']
    fig,ax=plt.subplots(4,1,figsize=(11,11),sharex=True)
    for key in ['名义预测推力利用率','后级请求推力最大利用率','L1预算利用率']:
        ax[0].plot(t,d[key],label=key)
    ax[0].axhline(1,color='k',linestyle='--');ax[0].legend();ax[0].set_ylabel('比值')
    ax[0].set_title('名义预算满足不代表后级请求或电机输入可行')
    ax[1].plot(t,d['虚拟合力残差_牛'],label='合力残差（牛）');ax[1].legend(loc='upper left');ax[1].set_ylabel('牛')
    right=ax[1].twinx();right.plot(t,d['虚拟力矩残差_牛米'],color='tab:orange',label='力矩残差（牛米）');right.set_ylabel('牛米');right.legend(loc='upper right')
    if max(d['虚拟合力残差_牛'].max(),d['虚拟力矩残差_牛米'].max())<1e-8:
        ax[1].set_ylim(0,1e-6);right.set_ylim(0,1e-6)
        ax[1].set_title('残差均小于1e-8（各自单位），处于数值舍入量级；未修改原始数据')
    ax[2].step(t,mode,where='post');ax[2].set_yticks([0,1,2]);ax[2].set_ylabel('分配模式');ax[2].set_title('0解析；1精确QP；2放松合力/力矩的QP（非严格可行）')
    ax[3].plot(t,1000*d['分配求解耗时_秒']);ax[3].axhline(10,color='r',linestyle='--');ax[3].set_ylabel('毫秒');ax[3].set_xlabel('物理任务时间（秒）')
    fig.tight_layout();fig.savefig(folder/'约束分配诊断.png',dpi=160);plt.close(fig)
    report={'模式采样数':{str(k):int(np.count_nonzero(mode==k)) for k in [0,1,2]},
        '最大不等式越界':float(d['最大不等式越界'].max()),
        '虚拟合力残差峰值_牛':float(d['虚拟合力残差_牛'].max()),
        '虚拟力矩残差峰值_牛米':float(d['虚拟力矩残差_牛米'].max()),
        '名义预测推力最大利用率':float(d['名义预测推力利用率'].max()),
        '后级请求推力最大利用率':float(d['后级请求推力最大利用率'].max()),
        '分配CPU平均_毫秒':float(1000*d['分配求解耗时_秒'].mean()),
        '分配CPU最大_毫秒':float(1000*d['分配求解耗时_秒'].max()),
        '采样时刻分配CPU超过10毫秒次数':int(np.count_nonzero(d['分配求解耗时_秒']>.01)),
        '边界':'仅记录50ms采样时刻；CPU统计不能代表全部100Hz周期。虚拟绳力不是实测拉力，名义预算不是完整电机约束。'}
    (folder/'约束分配诊断.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    (folder/'约束分配图说明.md').write_text('# 约束分配诊断图\n\n第一图：比较名义预测推力、后级请求推力与保守L1预算利用率。不同含义的比值共享无量纲纵轴。\n\n第二图：虚拟合力与力矩残差分轴标单位，反映分配请求是否可实现，不是位置误差或实测拉力。\n\n第三图：优化模式；软QP有非零残差时不得宣称满足原合力/力矩请求。\n\n第四图：采样时刻求解CPU耗时，红线是10ms控制周期；不代表已满足实时性。\n',encoding='utf-8')
    return report
