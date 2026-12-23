"""Stage transition analysis. No postflight quantities are input to flight control."""
from plan_grade_report import *
from plan_grade import NAME
from centroid_report import plt
import csv
import json
from pathlib import Path

plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False,
                     'axes.spines.right':False,'axes.spines.top':False})
def records(name):
    with (OUT/(name+'.csv')).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))

def continuous_start(t,warning,deadline):
    """Postflight lead time, anchored at first crossing. Not an online arrival rule."""
    if deadline is None:return None
    k=np.searchsorted(t.round(7),round(deadline,7))
    if k>=len(t) or abs(t[k]-deadline)>1.e-6 or not warning[k]:return None
    while k>0 and warning[k-1]:k-=1
    return float(t[k])

def handover():
    rows=[]
    fig,axes=plt.subplots(3,2,figsize=(12,8),sharex='col',layout='constrained')
    for row in records('绳向风险复核'):
        seed=int(row['风场'])
        p=base.spec(seed,'D')[1].parent
        trace=table(OUT,f'{seed}绳向风险')
        t=trace[:,0]
        warning=trace[:,2]>=10.
        actual=float(row['实际首次超10度秒']) if row['实际首次超10度秒'] else None
        start=continuous_start(t,warning,actual)
        x=table(p,'中文采样数据')
        err=np.linalg.norm(x[:,1:4]-x[:,4:7],axis=1)
        gap=table(p,'无人机间距数据',[0,1,2,3])
        alloc=table(p,'推力余量优化')
        used=alloc[:,1:4].max(axis=1)>NOMINAL*.945+1.e-8
        trigger=first_time(alloc[:,0],used)
        pos=first_time(x[:,0],err>.5)
        close=first_time(gap[:,0],gap[:,1:].min(axis=1)<5.5)
        k=None if start is None else int(np.argmin(abs(t-start)))
        pre=None if start is None else np.count_nonzero(used&(alloc[:,0]>=start-2)&(alloc[:,0]<start))*.01
        rows.append(dict(风场=seed,首次重分配秒=trigger,首次预警秒=row['首次预警秒'],连续至超限预警起点秒=start,
            连续提前秒=None if start is None else actual-start,首次绳向超限秒=actual,首次位置超限秒=pos,
            首次机距低于5点5米秒=close,连续预警起点原速率=None if k is None else trace[k,3],
            连续预警起点原目标=None if k is None else trace[k,4],此前两秒使用预留保护秒=pre,
            有预警无实际超限=bool(warning.any() and actual is None)))
        if seed not in (7246,7250):continue
        col=int(seed==7250)
        a,b,c=axes[:,col]
        a.plot(t,trace[:,3],color='#125d68',label='实际进度速率')
        a.plot(t,trace[:,4],color='#c27218',label='目标速率',ls='--')
        a.axhline(.2,ls=':',color='black')
        a.set(title=f'风场 {seed}',ylabel='进度速率（无量纲）',ylim=(.15,1.05))
        d=table(p,'控制误差诊断',[0,5,15,25])
        b.plot(t,trace[:,2],color='#bb751d',alpha=.8,label='短时外推')
        b.plot(d[:,0],d[:,1:].max(axis=1),color='#125d68',label='仿真实际')
        b.axhline(10.,ls=':',color='black')
        b.set_ylabel('绳向误差（度）')
        c.plot(x[:,0],err,color='#125d68',label='实际位置误差')
        c.axhline(.5,ls=':',color='black')
        c.set(xlabel='任务时间（秒）',ylabel='距离（米）')
        for ax in axes[:,col]:
            ax.set_xlim(120,t[-1]+.2)
            ax.axvline(actual,ls='--',color='#9f3737',lw=.9)
            ax.grid(alpha=.2)
            ax.legend(loc='upper left',ncol=2,fontsize=8)
    fig.suptitle('原调速器两场中止记录 · 遇风前后局部放大，红线为首次绳向超限')
    fig.savefig(OUT/'进度与绳向.png',dpi=140)
    plt.close(fig)
    save(OUT/'预警与约束顺序.csv',rows)

def power():
    a=records('动力分级闭环')
    fig,axs=plt.subplots(3,1,figsize=(11,8),sharex=True,layout='constrained')
    marks=['原动力']+[x['档位']+'%\n'+('全队' if x['机号']=='0' else x['机号']+'号') for x in a[1:]]
    for ax,col,name,limit in zip(axs,['位置峰值米','绳向峰值度','推力裁剪周期'],
            ['位置峰值（米）','绳向峰值（度）','推力裁剪（周期）'],[.5,10.,0.]):
        y=np.array([float(x[col]) for x in a])
        bars=ax.bar(np.arange(len(y)),y,color=['#186e72' if v<=limit else '#b55632' for v in y])
        ax.bar_label(bars,labels=[f'{v:.2f}' if limit else str(int(v)) for v in y],padding=3,fontsize=8)
        ax.axhline(limit,ls='--',lw=1.,color='#383733')
        ax.set_ylim(0,max(max(y)*1.22,limit*1.2,1.))
        ax.grid(axis='y',alpha=.2)
        ax.set_ylabel(name)
    axs[-1].set_xticks(np.arange(len(a)),marks)
    fig.suptitle('7241 固定进度 D 组 · 标注剩余推力上限与降额对象，橙色为该项超限')
    fig.savefig(OUT/'动力分级.png',dpi=140)
    plt.close(fig)

def pairs():
    a=records('合力时序对照')
    fig,axs=plt.subplots(2,2,figsize=(11,6.2),layout='constrained',sharex='col')
    for i,z in enumerate(a):
        p=ROOT.parent/z['原始记录']
        x=table(p,'中文采样数据')
        d=table(p,'控制误差诊断',[0,5,15,25])
        top,bottom=axs[:,i//2]
        style=dict(label=z['方法'],color=['#bd7427','#146772'][i%2])
        top.plot(x[:,0],np.linalg.norm(x[:,1:4]-x[:,4:7],axis=1),**style)
        bottom.plot(d[:,0],d[:,1:].max(axis=1),**style)
        if i%2:
            top.set_title('风场 '+z['风场'])
            bottom.set_xlabel('任务时间（秒）')
            for ax,lim,axis in [(top,.5,'实际位置误差（米）'),(bottom,10.,'实际绳向误差（度）')]:
                ax.set_xlim(141.,155.)
                ax.set_ylabel(axis)
                ax.axhline(lim,ls='--',lw=1.,color='black')
                ax.grid(alpha=.2)
                ax.legend(fontsize=8)
    fig.suptitle('固定进度 D 组 · 合力缺口修正前后，风廊局部放大')
    fig.savefig(OUT/'合力时序.png',dpi=140)
    plt.close(fig)

def timing():
    a=records('回收对照计时')
    assert len(a)==2
    fig,axes=plt.subplots(2,1,figsize=(11,6),sharex=True,layout='constrained')
    for ax,row in zip(axes,a):
        q=table(DATA/'回收对照',row['策略'])
        assert len(q)==25301
        np.testing.assert_allclose(q[:,1].max(),float(row['最长毫秒']),atol=1.e-6)
        t=np.floor(q[:,0]).astype(int)
        seconds=np.unique(t)
        ax.plot(seconds,[q[t==j,1].max() for j in seconds],color='#146772',label='每秒内最长控制段')
        ax.plot(seconds,[q[t==j,2].max() for j in seconds],color='#b55632',label='每秒内最长回收重叠')
        ax.axhline(10.,ls='--',color='black',label='10 毫秒')
        ax.set_ylabel(row['策略']+'（毫秒）')
        ax.set_ylim(bottom=0)
        ax.grid(alpha=.2)
        ax.legend(loc='upper left',fontsize=8,ncol=3)
    axes[1].set_xlabel('任务时间（秒，负值为预热）')
    fig.suptitle('7246 候选求解器 · 并发诊断，两行纵轴范围不同')
    fig.savefig(OUT/'回收与控制耗时.png',dpi=140)
    plt.close(fig)

def snapshot():
    paths=[*sorted((ROOT/'tools/experiments').glob('plan_*.py')),
           *sorted((ROOT/'src/control').glob('plan_*.py')),
           *sorted((ROOT/'tests').glob('test_plan_*.py'))]
    manifest={}
    for p in paths:
        dest=OUT/'本轮代码'/p.relative_to(ROOT)
        dest.parent.mkdir(parents=True,exist_ok=True)
        dest.write_bytes(p.read_bytes())
        manifest[p.relative_to(ROOT).as_posix()]=digest(dest)
    (OUT/'代码摘要.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf8')

if __name__=='__main__':
    import sys
    for method in sys.argv[1:] or ('进度','动力','时序','快照'):
        {'进度':handover,'动力':power,'时序':pairs,'计时':timing,'快照':snapshot}[method]()
