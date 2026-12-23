"""Post-flight audits and paired plots. No connection to the online estimator."""
import json
from pathlib import Path
import numpy as np
import robust_trial,matched_trial
from robust_trial import OUT,DATA,ROOT
groups=[g for i,r in enumerate(matched_trial.groups)
        for g in (*robust_trial.groups[2*i:2*i+2],r)]

def spec(index):
    group,v=divmod(index,3)
    return matched_trial.spec(group) if v==2 else robust_trial.spec(2*group+v)

from reserve_report import read,save,matrix,plt,digest
from reserve_report import summarize
from week2_report import mixed


def audit(i):
    g=groups[i]
    folder,=(DATA/g['名称']).glob('第*')
    job=spec(i)
    row,checks,_=summarize(g['名称'],folder)
    cfg=read(folder,'初始参数与来源')
    checks['工况复算']=(cfg['研究实验配置']==job.case_config and row['测量种子']==job.seed
                      and row['阵风种子']==job.wind_seed)
    raw,status=mixed(folder,'未知扰动反馈',[9])
    alloc=matrix(folder,'余量与张力分配')
    entry=matrix(folder,'单绳重建')
    act=matrix(folder,'执行器请求与实际')
    n=len(raw)
    # On a pre-actuator abort, one final observation/allocator row exists
    # without a command. Verify that row separately and retain it in raw data.
    extra=len(entry)-n
    checks['末帧匹配']=extra==row['未执行的末帧数'] and (extra==0 or (
        extra==1 and row['保护停止时刻_秒'] is not None and entry[-1,2]==0
        and abs(entry[-1,0]-row['保护停止时刻_秒']-2)<1e-8
        and abs(entry[-1,0]-act[-1,0]-.01)<1e-8 and abs(entry[-1,1]-entry[-1,0]+.04)<1e-8))
    row['未执行观测帧数']=extra
    entry=entry[:n]
    t=raw[:,0]+2
    source=(np.arange(n)-4)*.01
    available=source>=0
    health=np.repeat(available[:,None],3,axis=1)
    health[(source>=127.)&(source<129.),1]=False
    def equal(a,b):return np.allclose(a,b,rtol=0.,atol=1e-8)
    checks['时延同步']=equal(entry[:,0],t) and equal(raw[available,1],source[available]) and equal(
        entry[available,1],source[available]) and equal(raw[available,2],t[available])
    checks['失效标志']=np.array_equal(raw[:,6:9],health) and np.array_equal(entry[:,6:9],health)
    checks['测量未伪造']=np.all(raw[:,3:6][~health]==0.)
    checks['辅助窗口单列']=np.array_equal(status[:,0]=='角冲量辅助',entry[:,5].astype(bool))
    checks['预留复算']=np.max(act[:,1:4])<=931.95*.945+1.e-8
    trace=read(folder,'角冲量试验')
    eff=cfg['实际生效参数']
    plant=eff['真实生效参数']
    nominal=eff['估计生效参数']
    I='惯量_千克平方米'
    sensor=cfg['实际通信反馈']
    obs={11:'PartialObserver',12:'WindowObserver',13:'MatchedObserver'}[g['版本']]
    checks.update(观测器来源=trace['试验']==g and trace['观测器']==obs
                  and all(digest(folder/k)==v for k,v in trace['SHA256'].items()),
                  载荷惯量偏差=np.allclose(nominal[I],np.diag([37.5,63.75,93.75]),rtol=0,atol=1e-8)
                  and np.allclose(plant[I],np.array(nominal[I])*g['惯量比'],rtol=0,atol=1e-8),
                  其余载荷参数相同=plant['质量_千克']==45. and dict(plant,**{I:None})==dict(nominal,**{I:None}),
                  实际噪声=sensor['每轴姿态旋转向量标准差_度']==g['姿态'] and
                  sensor['每轴机体角速度标准差_弧度每秒']==g['角速'])
    line=matrix(folder,'挂点测力反馈',range(10))
    t=entry[:,1]
    fault=(t>=127)&(t<129)
    use=entry[:,2]==2
    x=matrix(folder,'中文采样数据',range(7))
    e=np.linalg.norm(x[:,1:4]-x[:,4:7],axis=1)
    active=entry[:,5]>0
    checks['估计边界']=np.all((entry[use,3]>10.)&(entry[use,3]<1000.)&(entry[use,4]<=12.))
    T=raw[:,3:6].copy()
    T[use,1]=entry[use,3]
    checks['辅助时张力保护']=np.all((T+alloc[:n,9:12])[active]>=.5*(T[active]+.5)-1.e-7)
    truth=np.linalg.norm(line[np.rint(t[use]*100).astype(int),4:7],axis=1)
    delta=entry[use,3]-truth
    row.update(名称=g['名称'],重建周期数=int(use.sum()),辅助窗口周期数=int(active.sum()),
               异常采样数=int(fault.sum()),重建RMSE_牛=float(np.sqrt(np.mean(delta**2))) if use.any() else None,
               重建最大绝对误差_牛=float(np.max(abs(delta))) if use.any() else None)
    # t is source physical time. Position is recorded on mission time after 2 s warmup.
    phases=[]
    for phase,start,stop in [('失效前',0.,125.04),('缺测接收期',125.04,127.04),
                             ('恢复后五秒',127.04,132.04),('后续航段',132.04,np.inf)]:
        sel=(x[:,0]>=start)&(x[:,0]<stop)
        control=(act[:,0]-2>=start)&(act[:,0]-2<stop)
        phases.append(dict(工况=g['名称'],阶段=phase,采样数=int(sel.sum()),
             位置峰值_米=max(e[sel],default=None),最小请求余量_牛=931.95-act[control,1:4].max() if control.any() else None))
    checks['真值时钟']=np.allclose(t[use],line[np.rint(t[use]*100).astype(int),0],atol=1e-8,rtol=0.)
    checks['仅第二绳失效时重建']=np.all(fault[use]) and np.all(entry[:,2][~use]==0)
    checks['复核不符项']='、'.join(k for k,v in checks.items() if k not in ('工况','复核通过','复核不符项') and not v)
    checks['复核通过']=not checks['复核不符项']
    row.update(组别=g['名称'].split('_')[0],版本=g['版本'],复核通过=checks['复核通过'],
               通过=bool(row['通过'] and checks['复核通过']),重建占计划比例=float(use.sum()/200),
               缺测辅助有效周期数=int(np.sum(fault & (entry[:,5]>0))),
               拒绝残差超限周期数=int(np.sum(fault & (entry[:,4]>12.))),
               重建记录摘要=digest(folder/'单绳重建.csv'))
    print(g['名称'],row['通过'],row['位置峰值_米'],row['重建周期数'],checks['复核不符项'],flush=True)
    return row,checks,phases,(x[x[:,0]<125.04],act[act[:,0]<127.04])


def plot(rows):
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','Noto Sans CJK SC','DejaVu Sans'],
                         'axes.unicode_minus':False,'font.size':10})
    fig,axes=plt.subplots(2,1,figsize=(12,6.5),layout='constrained')
    ticks=np.arange(len(rows)//3)
    for j,color,label in [(0,'#ab563a','E11  相邻帧差分'),(1,'#7b849e','E12  单边回归'),(2,'#00716f','E13  同窗力矩平衡')]:
        for ax,key,fmt in zip(axes,['重建周期数','位置峰值_米'],['%.0f','%.3f']):
            values=[r[key] for r in rows[j::3]]
            bars=ax.bar(ticks+(j-1)*.30,values,.285,color=color,label=label)
            ax.bar_label(bars,fmt=fmt,padding=3,fontsize=9,bbox=dict(facecolor='white',edgecolor='none',pad=.2))
            ax.set_xticks(ticks,[r['组别'] for r in rows[::3]])
            ax.set_axisbelow(True)
            ax.grid(axis='y',alpha=.18)
    axes[0].set(ylabel='重建帧数（计划 200 帧）',ylim=(0,245))
    axes[1].set(ylabel='已记录航程的位置峰值（米）',ylim=(0,max(.6,1.22*max(r['位置峰值_米'] for r in rows))))
    axes[1].axhline(.5,color='#84363c',lw=1,ls='--')
    fig.suptitle('第二绳测力中断 2 秒  |  重建覆盖与位置误差分开评估',fontsize=14)
    axes[0].legend(loc='upper center',ncol=3,frameon=False)
    fig.savefig(OUT/'重建与位置.png',dpi=155)
    plt.close(fig)


def fault_plot():
    """Keep interrupted traces truncated and show rejected frames as gaps."""
    fig,axes=plt.subplots(3,1,figsize=(11,7.7),layout='constrained')
    for g,color in zip(groups[:3],['#ab563a','#7b849e','#00716f']):
        p,=(DATA/g['名称']).glob('第*')
        x=matrix(p,'中文采样数据')
        a=matrix(p,'单绳重建')
        b=matrix(p,'挂点测力反馈',range(10))
        sel=(a[:,1]>=127.)&(a[:,1]<129.)
        src=np.rint(a[sel,1]*100).astype(int)
        tag='E'+str(g['版本'])
        axes[0].plot(a[sel,1]-2,a[sel,4],color=color,label=tag,lw=1.4)
        valid=a[sel,2]==2
        error=np.where(valid,a[sel,3]-np.linalg.norm(b[src,4:7],axis=1),np.nan)
        axes[1].plot(a[sel,1]-2,error,color=color,lw=1.4)
        axes[2].plot(x[:,0],np.linalg.norm(x[:,1:4]-x[:,4:7],axis=1),color=color,lw=1.6)
    axes[0].legend(ncol=3,loc='upper left',frameon=False)
    axes[0].set_ylim(top=2500.)
    axes[0].axhline(12.,ls='--',color='#29394e',lw=1)
    axes[0].set(yscale='log',ylabel='正交残差（牛·米，对数轴）',title='残差超过 12 牛·米时拒绝重建')
    axes[1].set(ylabel='重建值减真值（牛）',xlabel='采样任务时间（秒）',title='只显示被采纳的估计，空白表示没有可用重建')
    axes[1].axhline(0.,color='#283945',lw=.8)
    axes[2].axhline(.5,color='#84363c',lw=1,ls='--')
    axes[2].axvspan(125.04,127.04,color='#e2a932',alpha=.15)
    axes[2].set(xlim=(123.,136.),ylim=(0,None),ylabel='位置误差（米）',xlabel='任务时间（秒）',
                title='阴影表示收到失效信号的时段，曲线止于最后一帧或图示时间上限')
    for ax in axes:ax.grid(alpha=.14)
    fig.suptitle('角速度噪声单项  |  测量种子 6100、风场种子 7241',fontsize=14)
    fig.savefig(OUT/'失效窗口.png',dpi=150)
    plt.close(fig)


if __name__=='__main__':
    locked=read(OUT,'输入与代码摘要')
    changed=[k for k,v in locked.items() if digest(ROOT/k)!=v]
    if changed or groups!=read(OUT,'分组'):
        raise ValueError(('代码或配置摘要不符',changed))
    for i,g in enumerate(groups):
        folder,=(DATA/g['名称']).glob('第*')
        if not (folder/'角冲量试验.json').exists():
            raise FileNotFoundError('记录尚未封存 '+g['名称'])
    rows,checks,phases=[],[],[]
    for i,g in enumerate(groups):
        row,ok,segments,before=audit(i)
        rows.append(row)
        checks.append(ok)
        phases.extend(segments)
        if i%3:
            same=all(np.array_equal(a,b) for a,b in zip(previous,before))
            for j in (i-i%3,i):
                checks[j]['缺测前状态和推力逐值一致']=checks[j].get('缺测前状态和推力逐值一致',True) and same
                if not same:
                    checks[j]['复核不符项']+=' 缺测前配对差异'
                    checks[j]['复核通过']=rows[j]['通过']=rows[j]['复核通过']=False
        else:
            previous=before
    save(OUT/'对照验收.csv',rows)
    save(OUT/'独立复核.csv',checks)
    save(OUT/'分段指标.csv',phases)
    plot(rows)
    fault_plot()
    paths=['[{}](../../{}/山地运输回放.html)'.format(r['名称'],Path(r['原始记录']).as_posix()) for r in rows]
    (OUT/'回放索引.md').write_text('# 逐次回放\n\n'+'\n\n'.join(paths)+'\n',encoding='utf8')
    if not all(k['复核通过'] for k in checks):raise ValueError('复核未通过，检查独立复核.csv')
