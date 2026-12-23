"""Publication of audited logs only. Local numbering is in task time."""
import csv,json
import numpy as np
from blind_grade_trial import ROOT,DATA,OUT,PRIOR
from plan_grade_report import table,save,meta
from plan_timing import digest
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False,
                     'axes.spines.top':False,'axes.spines.right':False,'font.size':11})

def read(path):
    with path.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))

def plot(rows):
    fig,axes=plt.subplots(3,2,figsize=(11.8,8),sharex='col',layout='constrained')
    for col,(grade,start) in enumerate(((85,115),(90,140))):
        row,=[r for r in rows if r['风场']=='7241' and r['机号']=='1' and int(r['实际档位'])==grade]
        case=ROOT.parent/row['原始记录']
        a=table(case,'中文采样数据',range(7))
        err=a[:,1:4]-a[:,4:7]
        x=table(case,'执行器请求与实际',[0,1,2,3])
        x[:,0]-=2.
        q=table(case,'控制误差诊断',[0,5,15,25])
        ax=axes[:,col]
        ax[0].set_title(f'单机降额 {100-grade}%   ·   记录止于 {a[-1,0]:.2f} 秒')
        ax[0].plot(a[:,0],np.linalg.norm(err,axis=1),label='三维误差',color='#16546b')
        ax[0].plot(a[:,0],np.abs(err[:,2]),label='竖直误差绝对值',color='#dc883e',ls='--')
        ax[0].axhline(.5,color='#b8313b',ls=':',label='位置上限')
        ax[0].legend(loc='upper left',fontsize=9)
        for i in range(3):
            ax[1].plot(x[:,0],x[:,i+1],label=f'{i+1} 号机',lw=1.1)
        ax[1].axhline(float(row['控制上限牛']),color='#b8313b',ls=':',label='统一预算')
        ax[1].legend(loc='lower left',ncol=2,fontsize=8)
        ax[2].plot(q[:,0],q[:,1:].max(axis=1),color='#16546b')
        ax[2].axhline(10.,color='#b8313b',ls=':')
        for j,y in enumerate(('位置误差（米）','请求推力（牛，纵轴放大）','最大绳向跟踪误差（度）')):
            ax[j].grid(alpha=.18)
            ax[j].set_ylabel(y)
            ax[j].set_xlim(start,a[-1,0]+.08)
            if j!=1:ax[j].set_ylim(bottom=0)
            mask=(x[:,0]>=start)
            ax[1].set_ylim(x[mask,1:].min()-6,x[mask,1:].max()+6)
        ax[2].set_xlabel('任务时间（秒，局部放大）')
    fig.suptitle('风场 7241，1 号机物理降额   |   两次试验均提前停止',fontsize=16)
    fig.savefig(OUT/'两档失稳过程.png',dpi=150)
    plt.close(fig)

def deadlines(rows):
    details=[]
    for r in rows:
        if r['调度']=='直通':continue
        folder=(ROOT.parent/r['原始记录']).parent
        with np.load(folder/'反馈与请求.npz') as z:
            a=z['gate']
            for i in np.where(a[:,4]>0)[0]:
                details.append(dict(调度=r['调度'],风场=r['风场'],任务秒=round(i*.01-2,2),
                    调度输入毫秒=a[i,1]*1000,积压毫秒=a[i,2]*1000,指令来源任务秒=round(a[i,5]*.01-2,2),
                    连续保持周期=int(i-a[i,5])))
    save(OUT/'超期逐帧.csv',details)
    times=[]
    for file in sorted(OUT.glob('*计时/*汇总.csv')):
        row,=read(file)
        a=np.loadtxt(file.with_name(file.name.replace('汇总','')),delimiter=',',skiprows=1)
        assert a.shape==(25301,12) and int(row['超10毫秒数'])==int((a[:,1]>10).sum())
        assert max(float(row[k]) for k in ('推力最大差牛','力矩最大差牛米','目标绳力最大分量差牛'))<1.e-7
        segment=a[a[:,0]>=0]
        times.append(dict(批次=file.parent.name,**row,最慢任务秒=a[a[:,1].argmax(),0],
            起运后周期数=len(segment),起运后最大毫秒=segment[:,1].max(),起运后超期次数=int((segment[:,1]>10).sum())))
    save(OUT/'计时复核.csv',times)
    fig,ax=plt.subplots(2,1,figsize=(11.6,6.7),layout='constrained')
    for j,tag in enumerate(('冻结精简','数值核')):
        a=np.loadtxt(OUT/'配对计时'/f'裕度_7246_{tag}.csv',delimiter=',',skiprows=1)
        ax[0].scatter(a[:,0],a[:,1],color=['#a87556','#056480'][j],s=1,alpha=.55,label=tag)
    ax[0].axhline(10.,ls=':',color='#b8313b',label='10 毫秒周期')
    ax[0].legend(ncol=3,markerscale=4)
    ax[0].set_ylabel('计算耗时（毫秒）')
    ax[0].set_title('相同 7246 输入，两个入口分别回放 25,301 周期')
    for i,r in enumerate([r for r in rows if r['调度']!='直通']):
        marks=[d['任务秒'] for d in details if str(d['风场'])==r['风场'] and d['调度']==r['调度']]
        ax[1].scatter(marks,[i]*len(marks),s=45,marker='|',color='#b8313b')
        ax[1].text(252,i,r['保持次数']+' 次',va='center')
    labels=[r['调度']+' '+r['风场'] for r in rows if r['调度']!='直通']
    ax[1].set_yticks(range(len(labels)),labels)
    ax[1].set_ylim(-.5,len(labels)-.5)
    ax[1].set_title('闭环仿真中沿用上一有效指令的时刻，相邻周期标记可能重合')
    for a in ax:
        a.set_xlabel('任务时间（秒）')
        a.set_xlim(-2.,266.)
        a.grid(alpha=.18)
    fig.savefig(OUT/'控制耗时与超期保持.png',dpi=150)
    plt.close(fig)

def verify():
    cfg=meta(PRIOR,'整程配置')
    for name,h in cfg['代码'].items():
        assert digest(ROOT/name)==h==digest(PRIOR/'代码快照'/name)
    references=[r for r in read(PRIOR/'原生验收.csv') if r['实际档位']=='100']
    assert len(references)==10 and len({r['风场'] for r in references})==10
    for r in references:
        assert r['轨迹约束通过']=='True'
        case=ROOT.parent/r['原始记录']
        assert digest(case/'执行器请求与实际.csv')==r['执行摘要']
        assert digest(case/'中文采样数据.csv')==meta(case,'阶段统一验收')['终点验收']['原始CSV_SHA256']
    return references

if __name__=='__main__':
    print('冻结十场核对',len(verify()))
    rows=read(OUT/'盲降额与超期验收.csv')
    plot(rows)
    deadlines(rows)
