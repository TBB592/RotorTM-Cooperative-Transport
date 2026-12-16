"""Evaluate saved RotorTM runs, keeping peak and RMS errors separate."""
import sys
import json
import csv
from pathlib import Path
import numpy as np
from assess_stage_completion import evaluate
from core_charts import columns
from matplotlib.figure import Figure
from matplotlib.backends.backend_agg import FigureCanvasAgg


def read(path):
    return json.loads(path.read_text(encoding="utf8"))


def compare(out,groups):
    out.mkdir(exist_ok=True,parents=True)
    fig=Figure(figsize=(12,8),layout='constrained')
    FigureCanvasAgg(fig)
    axes=fig.subplots(3,len(groups),squeeze=False,sharex="col",sharey="row")
    rows=[]
    for col,group in enumerate(groups):
        reference=None
        for name,folder,color in zip(("Baseline","Impulse","Impulse + cable geometry"),group,("#475569","#D97706","#007F73")):
            cfg=read(folder/"初始参数与来源.json")
            s=read(folder/"结果摘要.json")
            a=evaluate(folder)
            sample=columns(folder/"中文采样数据.csv")
            if not a['终点验收']['记录覆盖完整任务']:
                raise ValueError("不能对不完整任务进行全程比较")
            wind=cfg["任务"]["环境"]["廊道扰动"]["随机阵风"]["种子"]
            seed=cfg["随机种子"]
            controls=dict(cfg["研究实验配置"])
            controls.pop("冲量补偿",None)
            signature=(cfg["统一基准"],cfg["任务"],seed,controls,cfg['物理积分步_秒'],cfg['非理想条件'])
            if reference is not None and reference!=signature:
                raise ValueError("实验参数或任务不一致")
            reference=signature
            t=sample['任务时间_秒']
            error=np.linalg.norm(np.column_stack([sample['载荷实际'+j+'_米']-sample['载荷参考'+j+'_米'] for j in 'XYZ']),axis=1)
            peak=int(np.argmax(error))
            d=columns(folder/'控制误差诊断.csv')
            rope=np.max([d[f'无人机{i}绳向误差_度'] for i in (1,2,3)],axis=0)
            gain=None
            if (folder/"冲量补偿.csv").is_file():
                gain=columns(folder/"冲量补偿.csv")["共同系数"].min()
            rows.append([seed,wind,name,s['位置RMSE_米'],error[peak],t[peak],sample['载荷实际X_米'][peak],s['载荷倾角峰值_度'],
                         rope.max(),a['最小实际拉力_牛'],a['最小机间距离_米'],s['总推力裁剪次数'],gain,a['终点验收']['终点条件通过'],
                         a['通过'],str(folder.resolve())])
            for ax,values in zip(axes[:,col],(error,sample['载荷倾角_度'],rope)):
                ax.plot(t,values,color=color,label=name,lw=1.25)
            axes[0,col].set_title(f"Sensor seed {seed}   /   wind seed {wind}")
        for i,ax in enumerate(axes[:,col]):
            ax.grid(True,alpha=.22)
            ax.set_xlim(0,t[-1])
            ax.set_ylim(bottom=0,top=1.08*max(np.max(line.get_ydata()) for panel in axes[i] for line in panel.lines))
            if i!=1:ax.axhline([.5,0,10][i],color='#AD2F38',ls='--',lw=1)
            if col==0:ax.set_ylabel(['Load position error (m)','Load tilt (deg)','Max cable direction error (deg)'][i])
        axes[2,col].set_xlabel("Mission time (s)")
    axes[0,0].legend(frameon=False,loc="upper left",fontsize=9)
    fig.suptitle("RotorTM   /   Three-aircraft mountain transport     •     Dashed lines mark acceptance limits")
    fig.savefig(out/"山地跟踪对比.png",dpi=150)
    with (out/"验收对比.csv").open('w',encoding='utf-8-sig',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow("测量种子,风种子,控制,位置RMSE米,最大误差米,峰值秒,峰值处实际X米,倾角峰值度,绳向偏差峰值度,最小张力牛,最小机距米,推力裁剪次数,最小共同系数,终点通过,完整通过,原始目录".split(','))
        writer.writerows(rows)
    for row in rows: print(*[round(v,4) if isinstance(v,float) else v for v in row[:-1]])


if __name__=="__main__":
    if len(sys.argv)<5 or (len(sys.argv)-2)%3:
        raise SystemExit("用法：mountain_comparison.py 报告目录 基线目录 仅冲量目录 冲量加绳向目录 [更多三元组]")
    paths=list(map(Path,sys.argv[2:]))
    compare(Path(sys.argv[1]),[paths[i:i+3] for i in range(0,len(paths),3)])
