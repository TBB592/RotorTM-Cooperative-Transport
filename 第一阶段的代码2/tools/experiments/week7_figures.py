"""Summarize paired development trials including truncated runs."""
import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from week7_trial import OUT,ROOT
from plan_grade_report import table

def read(name):
    with (OUT/name).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))

def main():
    rows=read('固定与调速对照.csv')
    results=read('在线调速验收.csv')
    assert [r['风场'] for r in rows]==[str(k) for k in range(7241,7251)]
    fig,ax=plt.subplots(3,1,figsize=(11,9.5),layout='constrained')
    i=np.arange(len(rows))
    for a,key,label,threshold in zip(ax[:2],['位置峰值米','绳向峰值度'],['位置峰值（米）','绳向峰值（度）'],[.5,10]):
        for group,w,color,name in [('D',-.18,'#527697','固定进度 D'),('E',.18,'#048275','在线调速 E')]:
            bars=a.bar(i+w,[float(r[group+key]) for r in rows],width=.35,color=color,label=name)
            if group=='E':
                for bar,row in zip(bars,rows):
                    if row['E通过']!='True':
                        bar.set_color('#be5043')
                        bar.set_hatch('//')
        a.axhline(threshold,color='#b74424',ls='--',lw=1.2,label='验收上限')
        a.set_xticks(i,[r['风场'] for r in rows])
        a.set_ylabel(label)
        a.grid(axis='y',alpha=.17)
    ax[0].legend(ncol=3)
    ax[0].set_title('普通风廊开发集 · 斜纹表示未通过，提前停止的试验只显示停止前峰值')
    for r in results:
        p=ROOT.parent/r['原始记录']
        q=table(p,'在线进度',[0,2])
        j=(q[:,0]>=135)&(q[:,0]<=181)
        fail=r['轨迹约束通过']!='True'
        ax[2].plot(q[j,0],q[j,1],color='#b74424' if fail else '#087f73',alpha=1 if fail else .42,
                   lw=2.2 if fail else 1.1,label=r['风场']+' 未通过' if fail else None)
    ax[2].set_ylabel('进度速率（局部放大）')
    ax[2].set_xlabel('任务时间（秒，局部放大）')
    ax[2].legend(loc='lower right')
    ax[2].grid(alpha=.2)
    fig.savefig(OUT/'固定与在线进度对比.png',dpi=145)
    plt.close(fig)

if __name__=='__main__':
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False,
                         'axes.spines.top':False,'axes.spines.right':False,'font.size':11})
    main()
