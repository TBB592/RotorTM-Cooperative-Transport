"""Complete the original ten development pairs; keep extra trials separate."""
import argparse
import csv
from pathlib import Path
import numpy as np

from plan_allocation_trial import SEEDS,DATA,ROOT
from plan_allocation_report import audit,compare
from plan_allocation_evidence import save,meta,table
from plan_timing import OUT
from plan_force_balance import export


def pair_config(left,right):
    """Exclude only documented controller switches, never normalize the physics."""
    a,b=[meta(p,'初始参数与来源') for p in (left,right)]
    for k in ('起始真实状态','上游源码SHA256','实际通信反馈','物理积分步_秒','控制周期_秒','执行器模型',
              '随机种子','实际生效参数','控制增益生效值','真实配置文件快照','配置文件快照'):
        if a[k]!=b[k]:raise ValueError('配对物理或控制条件不同 '+k)
    assert a['任务']['环境']==b['任务']['环境']
    for s in (a,b):
        cfg=s['研究实验配置']
        assert cfg['执行器']['可用推力比例']==[1.]*3
        assert cfg['标量测力']['失效区间']==[] and cfg['标量测力']['噪声_牛']==.5
        assert cfg['通信时延_秒']==.04 and cfg['执行器']['时间常数_秒']==.05
        assert not {'协同调速','爬升参考限速'}&cfg['未知扰动控制'].keys()
    control=b['研究实验配置']['未知扰动控制']
    assert control.pop('余量控制')['预留比例']==.055
    assert control.pop('平衡分配')==[.8,.28,50.,.8]
    assert control['组']=='D'
    control['组']='C'
    assert a['研究实验配置']==b['研究实验配置']


def folder(batch,seed,mode):
    parent=DATA/batch/f'{seed}_{mode}_正常测力'
    paths=list(parent.glob('第*/阶段统一验收.json'))
    if len(paths)!=1:raise ValueError(f'{parent} 完整验收文件数 {len(paths)}')
    return paths[0].parent


def plot(pairs,rows):
    from centroid_report import plt
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False})
    fig,axes=plt.subplots(3,1,figsize=(11,8),sharex=True,layout='constrained')
    x=np.arange(len(pairs))
    for a,metric,lim,desc in zip(axes,('位置峰值米','绳向峰值度','机距最小米'),(.5,10.,4.5),
                                ('最大位置误差（米）','最大绳向误差（度）','最小机距（米）')):
        for m,label,color,shift in [('C','原组','#ac5727',-.17),('D','对照组','#146772',.17)]:
            val=np.array([p[label+metric] for p in pairs])
            a.bar(x+shift,val,width=.33,label=m,color=color)
            for i,p in enumerate(pairs):
                one=rows[p['风场'],False,m][0]
                if one['异常']:
                    a.scatter(i+shift,val[i],marker='x',s=45,color='black',zorder=3)
        a.axhline(lim,color='#292d32',ls='--',lw=1.2)
        a.set_ylabel(desc)
        a.set_ylim(0,a.get_ylim()[1]*1.1)
        a.grid(axis='y',alpha=.2)
    axes[0].legend(ncol=2)
    axes[-1].set(xticks=x,xticklabels=[p['风场'] for p in pairs],xlabel='开发风场种子')
    fig.suptitle('正常动力，固定进度 · 每对取相同已记录时段，叉号标记中止组')
    fig.savefig(OUT/'十场共同时间对照.png',dpi=150)
    plt.close(fig)


def run(first,other):
    assert first.isalnum() and other.isalnum()
    OUT.mkdir(parents=True,exist_ok=True)
    archives={}
    trials={}
    targets={}
    for seed in SEEDS:
        batch=first if seed in (7241,7246) else other
        c,d=[folder(batch,seed,m) for m in ('C','D')]
        pair_config(c,d)
        for m,p in [('C',c),('D',d)]:
            manifest=meta(p.parent,'运行配置')
            if not archives:archives=manifest['代码']
            if manifest['代码']!=archives:raise ValueError('分配器或入口代码版本混杂')
            row,y,ref=audit(p)
            assert (row['风场'],row['测力中断'],row['组别'])==(seed,False,m)
            trials[seed,False,m]=row,y,ref
            print(seed,m,row['全项通过'],row['异常'],row['位置峰值米'],flush=True)
        targets[seed]=d
    pairs=compare(trials)
    assert len(pairs)==10 and len(trials)==20
    save(OUT/'固定进度二十次验收.csv',[r for r,_,_ in trials.values()])
    save(OUT/'十对共同时间.csv',pairs)
    plot(pairs,trials)
    export(targets,OUT)


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--first',default='首批')
    cli.add_argument('--other',default='正常动力补齐')
    args=cli.parse_args()
    run(args.first,args.other)
