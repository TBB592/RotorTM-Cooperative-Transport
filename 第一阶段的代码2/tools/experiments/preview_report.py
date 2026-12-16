"""Compare only complete, matched RotorTM trajectories. Rebuild from saved records."""
from pathlib import Path
import csv
import json
import sys
import numpy as np
from matplotlib.figure import Figure
from matplotlib.backends.backend_agg import FigureCanvasAgg

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
import project_paths
from core_charts import columns
from large_transport_replay import write_replay


def read(folder,name):
    return json.loads((folder/name).read_text(encoding='utf-8'))


def report(dataset,out):
    out.mkdir(parents=True,exist_ok=True)
    names=['仅重定时对照','风区预瞄候选','预瞄载荷反馈','预瞄增强反馈']
    labels=['Timing only','Wind preview','Preview + feedback','Preview + stronger feedback']
    cases={}
    for method in names:
        for file in sorted((dataset/method).glob('第*/阶段统一验收.json')):
            p=file.parent
            cfg=read(p,'初始参数与来源.json')
            wind=cfg['任务']['环境']['廊道扰动']['随机阵风']['种子']
            key=(cfg['随机种子'],wind)
            if method in cases.setdefault(key,{}):
                raise ValueError("包含重复种子，请先将目标批次单独列出")
            cases[key][method]=p
    fig=Figure(figsize=(5*len(cases),7.5),layout="constrained")
    FigureCanvasAgg(fig)
    axes=fig.subplots(3,len(cases),sharex=True,sharey='row',squeeze=False)
    results=[]
    for c,((seed,wind),group) in enumerate(sorted(cases.items())):
        ref=None
        if len(group)<2:raise ValueError('配对记录不全')
        for i,name in enumerate(names):
            if name not in group:continue
            folder=group[name]
            a=read(folder,'阶段统一验收.json')
            if not a['终点验收']['记录覆盖完整任务']:
                raise ValueError("存在中断记录，不允许按完成任务汇总")
            s=read(folder,'结果摘要.json')
            cfg=read(folder,'初始参数与来源.json')
            d=columns(folder/'中文采样数据.csv')
            u=columns(folder/'控制误差诊断.csv')
            reference=np.column_stack([d['任务时间_秒']]+[d[f'载荷参考{axis}_米'] for axis in 'XYZ'])
            if ref is not None:
                np.testing.assert_allclose(ref,reference,rtol=0,atol=1e-7)
                if baseline!=cfg['统一基准']:raise ValueError("平台不一致")
            ref=reference
            baseline=cfg['统一基准']
            err=np.linalg.norm(np.column_stack([d[f'载荷实际{axis}_米'] for axis in 'XYZ'])-ref[:,1:],axis=1)
            cable_error=np.max([u[f'无人机{j}绳向误差_度'] for j in (1,2,3)],axis=0)
            j=int(np.argmax(err))
            results.append([seed,wind,name,cfg['任务']['总任务时间_秒'],s['位置RMSE_米'],err[j],ref[j,0],
                            s['载荷倾角峰值_度'],max(cable_error),a['最小实际拉力_牛'],a['最小机间距离_米'],
                            s['实际速度峰值_米每秒'],s['总推力裁剪次数'],a['通过'],folder.name])
            for ax,y in zip(axes[:,c],(err,cable_error,d['载荷倾角_度'])):
                zone=(ref[:,1]>=197)&(ref[:,1]<=230)
                ax.plot(ref[zone,0],y[zone],label=labels[i],color=['#64748b','#e07a1a','#00786d','#6949af'][i],lw=1.4)
            write_replay(folder)
        axes[0,c].set_title(f"Motion sensor {seed} / wind {wind}")
        axes[2,c].set_xlabel("Mission time (s)")
        for i,ax in enumerate(axes[:,c]):
            ax.grid(alpha=.2)
            if i<2:ax.axhline([.5,10][i],color="#9f2530",ls="--",lw=.9)
    for i,k in enumerate(("Load position error (m)","Max cable tracking error (deg)","Load tilt (deg)")):
        axes[i,0].set_ylabel(k)
        axes[i,0].set_ylim(bottom=0)
    axes[0,0].legend(frameon=False,fontsize=8)
    fig.suptitle("RotorTM    /    Wind corridor detail    •    Same reference timing within each panel")
    fig.savefig(out/"风廊同速对照.png",dpi=140)
    with (out/"风区预瞄结果.csv").open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow("测量种子,风场种子,方法,总参考秒,位置RMSE米,最大误差米,峰值时刻秒,最大倾角度,绳向误差度,最低绳力牛,最小机距米,峰值速度米每秒,推力裁剪次数,全程通过,记录".split(","))
        w.writerows(results)
    for row in results:
        print(*[round(v,4) if isinstance(v,float) else v for v in row[:-1]])


if __name__=='__main__':
    report(Path(sys.argv[1]),Path(sys.argv[2]))
