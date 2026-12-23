"""Descriptive summaries of the ten C/D pairs and controller timing samples."""
import csv
import json
from pathlib import Path
import hashlib
import numpy as np
from scipy.stats import beta
from plan_timing import OUT,STORE,ROOT
from plan_allocation_evidence import save
from centroid_report import plt


def read(file):
    with file.open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def paired():
    rows=read(OUT/'固定进度二十次验收.csv')
    common=read(OUT/'十对共同时间.csv')
    assert len(common)==10 and len(rows)==20
    report=[]
    for mode,field in [('C','原组'),('D','对照组')]:
        group=[x for x in rows if x['组别']==mode]
        assert sorted(int(x['风场']) for x in group)==list(range(7241,7251))
        k=sum(x['全项通过']=='True' for x in group)
        n=len(group)
        # Clopper-Pearson under the independent Bernoulli model. Descriptive only.
        left=0. if not k else beta.ppf(.025,k,n-k+1)
        right=1. if k==n else beta.ppf(.975,k+1,n-k)
        record=dict(组别=mode,次数=n,轨迹约束通过=k,保护中止=sum(bool(x['异常']) for x in group),
                    到终点并保持=sum(x['终点通过']=='True' for x in group),通过比例=k/n,
                    二项模型区间下界=left,二项模型区间上界=right,
                    已执行硬裁剪周期=sum(int(x['已执行硬裁剪周期']) for x in group),
                    并发运行超时周期=sum(int(x['超10毫秒数']) for x in group))
        for key,f in [('共同时间位置峰值米','位置峰值米'),('共同时间绳向峰值度','绳向峰值度'),
                      ('共同时间机距最小米','机距最小米')]:
            v=[float(x[field+f]) for x in common]
            record[key+'均值']=np.mean(v)
            record[key+'中位数']=np.median(v)
            record[key+'最差']=min(v) if '机距' in key else max(v)
        report.append(record)
    save(OUT/'开发对照统计.csv',report)


def timing(tag):
    stats=read(OUT/tag/'单进程计时.csv')
    assert len(stats)==2
    fig,axes=plt.subplots(2,1,figsize=(11,6.2),sharex=True,layout='constrained')
    late=[]
    for ax,row in zip(axes,stats):
        label=row['算法']
        table=np.loadtxt(STORE/tag/(label+'耗时.csv'),delimiter=',',skiprows=1,encoding='utf-8-sig')
        assert len(table)==int(row['周期数'])==25301
        assert np.max(np.abs(table[:,1]-table[:,2]-table[:,3]-table[:,10]))<1.e-5
        samples=read(STORE/tag/(label+'耗时.csv'))
        assert len(samples)==len(table)
        # Subtimers overlap. Keep the original fields instead of summing them.
        for sample in samples:
            if float(sample['含记录毫秒'])>10.:
                late.append(dict(算法=label,控制超时=float(sample['控制段毫秒'])>10.,**sample))
        assert sum(r['算法']==label and r['控制超时'] for r in late)==int(row['超10毫秒数'])
        grouped=np.floor(table[:,0]).astype(int)
        times=np.unique(grouped)
        high=[table[grouped==i,1].max() for i in times]
        avg=[table[grouped==i,1].mean() for i in times]
        ax.plot(times,high,color='#17667b',label='每秒内最长')
        ax.plot(times,avg,color='#d08727',label='每秒内平均')
        ax.axhline(10.,color='#963e39',ls='--',label='10 毫秒')
        ax.set(ylabel=label+'耗时（毫秒）')
        ax.grid(alpha=.2)
        ax.legend(ncol=3,fontsize=8)
    with (OUT/tag/'超时明细.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=['算法','控制超时',*samples[0]])
        writer.writeheader()
        writer.writerows(sorted(late,key=lambda r:-float(r['控制段毫秒'])))
    top=max(ax.get_ylim()[1] for ax in axes)
    for ax in axes:ax.set_ylim(0,top*1.12)
    axes[-1].set_xlabel('任务时间（秒，负值为预热）')
    fig.suptitle('7246 号 D 组单进程测量重放 · 控制段耗时，不含物理积分与文件读写')
    fig.savefig(OUT/tag/'控制耗时.png',dpi=150)
    plt.close(fig)


def snapshot():
    files=[*sorted((ROOT/'tools/experiments').glob('plan_*.py')),ROOT/'src/control/plan_box.py',
           *sorted((ROOT/'tests').glob('test_plan_*.py'))]
    snapshots=OUT/'本轮代码'
    snapshots.mkdir(exist_ok=True)
    manifest={}
    for p in files:
        target=snapshots/p.relative_to(ROOT)
        target.parent.mkdir(parents=True,exist_ok=True)
        b=p.read_bytes()
        target.write_bytes(b)
        manifest[p.relative_to(ROOT).as_posix()]=hashlib.sha256(b).hexdigest()
    (OUT/'本轮代码摘要.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf8')


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--tag',default='单进程')
    args=parser.parse_args()
    if not args.tag.isalnum():raise ValueError('无效批次')
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False})
    paired()
    timing(args.tag)
    snapshot()
