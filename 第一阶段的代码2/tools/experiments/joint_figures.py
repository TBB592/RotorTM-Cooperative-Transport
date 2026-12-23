"""Paired comparisons. All plots use recorded values, including stopped trials."""
import csv,json
from joint_segment import ROOT,OUT,DATA
from plan_grade_report import save,table
from accept_trial import digest
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
import numpy as np
plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,'font.size':11})

def read(path):
    with path.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def compare():
    old=OUT.parent/'五六周约束验收复测_20261222'
    last={int(r['风场']):r for r in read(old/'完整闭环验收.csv') if r['预算']=='原预留'}
    trials=read(OUT/'原生验收.csv')
    current={int(r['风场']):r for r in trials if r['实际档位']=='100'}
    assert sorted(current)==sorted(last)==list(range(7241,7251))
    lock=json.loads((OUT/'整程配置.json').read_text(encoding='utf8'))
    assert len(trials)==len(lock['工况']) and all(r['方案']==lock['方案'] for r in trials)
    for rel,h in lock['代码'].items():
        assert digest(OUT/'代码快照'/rel)==h
    pairs=[]
    for i,r in current.items():
        prev=last[i]
        a,b=[table(ROOT.parent/z['原始记录'],'中文采样数据',range(7)) for z in (prev,r)]
        n=min(len(a),len(b))
        np.testing.assert_allclose(a[:n,[0,4,5,6]],b[:n,[0,4,5,6]],rtol=0.,atol=1.e-8)
        def err(x):return np.linalg.norm(x[:n,1:4]-x[:n,4:7],axis=1)
        ea,eb=err(a),err(b)
        pairs.append(dict(风场=i,上一轮通过=prev['轨迹约束通过'],本轮通过=r['轨迹约束通过'],共同截止秒=a[n-1,0],
            原共同峰值米=ea.max(),新共同峰值米=eb.max(),原共同均方根米=np.sqrt(np.mean(ea**2)),新共同均方根米=np.sqrt(np.mean(eb**2)),
            原已记录绳向度=prev['绳向峰值度'],新已记录绳向度=r['绳向峰值度'],原中止=prev['中止原因'],新中止=r['中止原因']))
    save(OUT/'十场同时间配对.csv',pairs)
    fig,axs=plt.subplots(2,2,figsize=(12,7),layout='constrained',gridspec_kw={'height_ratios':[1,1]})
    for ax,key,title,limit in zip(axs.ravel(),['位置峰值米','绳向峰值度','最小机距米','位置均方根米'],
         ['位置峰值（米）','绳向误差峰值（度）','最小机距（米）','位置均方根误差（米）'],[.5,10.,4.5,None]):
        for db,c,name,mark in [(last,'#a34c27','上轮预张反馈','o'),(current,'#006676','本轮联合分配','s')]:
            ax.plot(list(db),[float(r[key]) for r in db.values()],marker=mark,c=c,label=name)
            for i,r in db.items():
                if r['中止原因']:ax.scatter(i,float(r[key]),marker='x',s=100,c='black',zorder=5)
        if limit is not None:ax.axhline(limit,ls='--',color='#434343',lw=1.)
        ax.set_ylabel(title)
        ax.set_xticks(list(current))
        ax.tick_params(axis='x',labelsize=9)
        ax.set_ylim(bottom=0)
        ax.grid(alpha=.18)
    axs[0,0].legend(frameon=False)
    fig.suptitle('正常动力普通风廊  |  各场已记录全段，叉号为中止，虚线为原门槛')
    fig.savefig(OUT/'十场结果.png',dpi=130)
    plt.close(fig)
    fig,axes=plt.subplots(2,2,figsize=(12,6),layout='constrained',sharex=True)
    for ax,i in zip(axes.ravel(),[7242,7247,7248,7249]):
        p=ROOT.parent/current[i]['原始记录']
        x=table(p,'中文采样数据',range(7))
        d=table(p,'控制误差诊断',[0,5,15,25])
        ax.plot(x[:,0],np.linalg.norm(x[:,1:4]-x[:,4:7],axis=1)/.5,c='#006676',label='位置误差 / 0.5 米')
        ax.plot(d[:,0],d[:,1:].max(axis=1)/10.,c='#ae582b',label='绳向误差 / 10°')
        ax.set_title(str(i))
        ax.axhline(1.,color='black',ls='--',lw=1)
        ax.set_xlim(139,161)
        ax.set_ylim(bottom=0)
        ax.grid(alpha=.18)
    axes[0,0].legend(loc='upper left',fontsize=8,frameon=False)
    fig.supxlabel('任务时间（秒）')
    fig.supylabel('误差与各自门槛之比')
    fig.suptitle('风廊附近时序局部放大  |  比值超过 1 即超限')
    fig.savefig(OUT/'风廊误差.png',dpi=130)
    plt.close(fig)
if __name__=='__main__':compare()
