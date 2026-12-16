"""Pair all attempted runs, preserving the time at which either stopped."""
import csv
from pathlib import Path
import numpy as np
from scipy.stats import beta,binomtest
from margin_trials import ROOT
from reserve_report import plt,save,matrix
import json

OUT=ROOT.parent/'报告/协同抗扰_20261215'
GROUPS=['同机基线','开发验证','冻结验证','消融','单项扰动','深预留','极限预留']


def load(g):
    with (OUT/(g+'验收.csv')).open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def pair(a,b):
    i,j=(int(a[k]) for k in ['测量种子','阵风种子'])
    assert i==int(b['测量种子']) and j==int(b['阵风种子'])
    x,y=(matrix(ROOT.parent/r['原始记录'],'中文采样数据',range(7)) for r in (a,b))
    n=min(len(x),len(y))
    assert np.allclose(x[:n,0],y[:n,0],atol=1.e-8,rtol=0.)
    z=dict(测量种子=i,阵风种子=j,共同记录截止秒=x[n-1,0])
    for r,w,k in [(a,x,'E9'),(b,y,'E10')]:
        z[k+'通过']=r['通过']=='True'
        z[k+'时长秒']=float(r['时间_秒'])
        z[k+'已记录峰值米']=float(r['位置峰值_米'])
        z[k+'共同时段峰值米']=np.linalg.norm(w[:n,1:4]-w[:n,4:7],axis=1).max()
        z[k+'最小间距米']=float(r['最小间距_米'])
        z[k+'张力峰值牛']=float(r['张力模峰值_牛'])
        z[k+'失败项']=r['失败项']
        z[k+'停止原因']=r['异常']
    return z


def compare():
    source=OUT.parent/'五六周动力余量_20261214/全航程验收.csv'
    with source.open(encoding='utf-8-sig') as f:
        prev={r['工况']:r for r in csv.DictReader(f)}
    dev=[prev[('开发'+str(i+1) if i<4 else '留出'+str(i-3))] for i in range(10)]
    pairs=[pair(a,b) for a,b in zip(dev+load('同机基线')[2:], load('开发验证')+load('冻结验证'))]
    assert len(pairs)==16
    save(OUT/'同种子与共同时间对照.csv',pairs)
    stats=[]
    for tag,pool in [('开发',pairs[:10]),('新增',pairs[10:])]:
        plus=sum(r['E10通过'] and not r['E9通过'] for r in pool)
        minus=sum(r['E9通过'] and not r['E10通过'] for r in pool)
        for k in ('E9','E10'):
            m=sum(r[k+'通过'] for r in pool)
            n=len(pool)
            v=[r[k+'已记录峰值米'] for r in pool]
            stats.append(dict(样本=tag,算法=k,通过=m,任务=n,精确下限=beta.ppf(.025,m,n-m+1) if m else 0,
                         精确上限=beta.ppf(.975,m+1,n-m) if m<n else 1,已记录峰值均值=np.mean(v),中位数=np.median(v),最差=max(v),
                         配对检验双侧p=binomtest(plus,plus+minus,.5).pvalue if tag=='新增' and plus+minus else None))
    save(OUT/'统计与区间.csv',stats)
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','Noto Sans CJK SC','DejaVu Sans'],
                         'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False})
    fig,axs=plt.subplots(2,1,figsize=(11,7),layout='constrained')
    for ax,pool,title in zip(axs,[pairs[:10],pairs[10:]],['开发风廊','新增风廊']):
        x=np.arange(len(pool))
        for name,dx,c in [('E9',-.18,'#697787'),('E10',.18,'#047a70')]:
            v=[r[name+'已记录峰值米'] for r in pool]
            bars=ax.bar(x+dx,v,width=.34,color=c,label=name)
            ax.bar_label(bars,labels=[f'{y:.2f}'+('' if r[name+'通过'] else ' ×') for r,y in zip(pool,v)],fontsize=9,padding=3)
        ax.axhline(.5,ls='--',lw=1,color='#be402c')
        ax.set_xticks(x,[str(r['阵风种子']) for r in pool])
        ax.set(ylim=(0,max(r['E10已记录峰值米'] for r in pool)*1.24),ylabel='已记录位置峰值（米）',xlabel='阵风种子')
        ax.set_title(title,loc='left')
        ax.grid(axis='y',alpha=.13)
    axs[0].legend(ncol=2)
    fig.suptitle('E9 与 E10 同种子对照    |    虚线为 0.5 米，× 含保护中止，未完成航程不可直接比较峰值',fontsize=14)
    fig.savefig(OUT/'同种子对照.png',dpi=160)
    plt.close(fig)
    fig,axs=plt.subplots(4,2,figsize=(12,9),sharex=True,layout='constrained')
    for col,k in enumerate([1,5]):
        for r,label,c in [(load('同机基线')[2+k],'E9','#697787'),(load('冻结验证')[k],'E10','#047a70')]:
            f=ROOT.parent/r['原始记录']
            x=matrix(f,'中文采样数据')
            pos=x[:,[18,19,20,36,37,38,54,55,56]].reshape(-1,3,3)
            gap=np.min(np.linalg.norm(pos-np.roll(pos,1,axis=1),axis=2),axis=1)
            assert abs(gap.min()-float(r['最小间距_米']))<1e-5
            line=matrix(f,'挂点测力反馈',range(10))
            tension=np.linalg.norm(line[:,1:].reshape(-1,3,3),axis=2)
            ys=[(x[:,0],np.linalg.norm(x[:,1:4]-x[:,4:7],axis=1)),(x[:,0],gap),
                (line[:,0]-2,tension.max(axis=1))]
            for ax,(t,v) in zip(axs[:,col],ys):
                ax.plot(t,v,color=c,label=label,lw=1.4)
            if label=='E10':
                z=matrix(f,'内力优化')
                axs[3,col].plot(z[:,0],z[:,19],color=c)
        for ax in axs[:,col]:
            ax.set_xlim(121,148)
            ax.grid(alpha=.18)
        for ax,y in zip(axs[:2,col],[.5,4.5]):
            ax.axhline(y,color='#bc4522',ls='--',lw=1)
        axs[0,col].set_title(str(8531+k)+'  |  '+('由中止变为通过' if k==1 else '由通过变为中止'))
        axs[3,col].set_xlabel('任务时间（秒）')
    axs[0,0].legend(ncol=2)
    for ax,y in zip(axs[:,0],['位置误差（米）','最小机距（米）','最大仿真张力（牛）','E10 内力比例']):
        ax.set_ylabel(y)
    fig.suptitle('两组相反的结果    |    局部放大，曲线仅绘至各自末次记录',fontsize=15)
    fig.savefig(OUT/'改善与退步.png',dpi=155)
    plt.close(fig)


def index():
    rows=[]
    notes=['# 各次实验原始记录与回放','']
    for g in GROUPS:
        notes+=['## '+g,'']
        for r in load(g):
            loc='../../'+Path(r['原始记录']).as_posix()
            for p in ['山地运输回放.html','阶段统一验收.json','执行器请求与实际.csv']:
                assert (OUT/loc/p).exists(),(loc,p)
            notes.append(f"- {r['名称']}　[原始文件](<{loc}/>)　[回放](<{loc}/山地运输回放.html>)　[验收](<{loc}/阶段统一验收.json>)")
            rows.append(r)
        notes.append('')
    assert len(rows)==51 and all(r['复核通过']=='True' for r in rows)
    save(OUT/'全部试验.csv',rows)
    (OUT/'记录索引.md').write_text('\n'.join(notes),encoding='utf8')


if __name__=='__main__':
    import sys
    compare()
    if '--partial' not in sys.argv:
        index()
