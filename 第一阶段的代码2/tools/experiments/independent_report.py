"""Independent offline checks on E13 and E14."""
import json
import csv
import sys
from pathlib import Path
import numpy as np
from independent_trial import OUT,DATA,ROOT,groups,spec,previous,moment
from reserve_report import read,save,matrix,plt,digest,summarize,PREVIOUS
from week2_report import mixed
from scipy.spatial.transform import Rotation


def rms(e):
    return float(np.sqrt(np.mean(e**2))) if e.size else None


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
    if g['缺测']:health[(source>=127.)&(source<129.),1]=False
    def equal(a,b):return np.allclose(a,b,rtol=0.,atol=1e-8)
    checks['时延同步']=equal(entry[:,0],t) and equal(raw[available,1],source[available]) and equal(
        entry[available,1],source[available]) and equal(raw[available,2],t[available])
    checks['失效标志']=np.array_equal(raw[:,6:9],health) and np.array_equal(entry[:,6:9],health)
    checks['测量未伪造']=np.all(raw[:,3:6][~health]==0.)
    checks['辅助窗口单列']=np.array_equal(status[:,0]=='角冲量辅助',entry[:,5].astype(bool))
    checks['预留复算']=np.max(act[:,1:4])<=931.95*.945+1.e-8
    trace=read(folder,'双侧试验')
    cond=previous.groups[g['配对']]
    eff=cfg['实际生效参数']
    plant=eff['真实生效参数']
    nominal=eff['估计生效参数']
    I='惯量_千克平方米'
    sensor=cfg['实际通信反馈']
    obs={14:'ImpulseObserver',11:'PartialObserver',12:'WindowObserver',13:'MatchedObserver'}[g['版本']]
    checks.update(观测器来源=trace['试验']==g and trace['观测器']==obs
                  and all(digest(folder/'附加源码'/k)==v for k,v in trace['SHA256'].items()),
                  载荷惯量偏差=np.allclose(nominal[I],np.diag([37.5,63.75,93.75]),rtol=0,atol=1e-8)
                  and np.allclose(plant[I],np.array(nominal[I])*cond['惯量比'],rtol=0,atol=1e-8),
                  其余载荷参数相同=plant['质量_千克']==45. and dict(plant,**{I:None})==dict(nominal,**{I:None}),
                  实际噪声=sensor['每轴姿态旋转向量标准差_度']==cond['姿态'] and
                  sensor['每轴机体角速度标准差_弧度每秒']==cond['角速'])
    line=matrix(folder,'挂点测力反馈',range(10))
    t=entry[:,1]
    fault=(t>=127)&(t<129)&g['缺测']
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
    limits=np.array(cfg['执行器模型']['逐机可用推力上限_牛'])
    checks['预算配对']=equal(limits,931.95*np.asarray(job.case_config['执行器']['可用推力比例'])) and equal(cfg['统一基准']['单机预算_牛'],[931.95]*3)
    if g['衰减机号']:
        ref=read(next((PREVIOUS/'标量风廊').glob('第0001次*')),'初始参数与来源')
        model=dict(ref['执行器模型'])
        model['逐机可用推力上限_牛']=limits.tolist()
        checks['动力基准固定']=cfg['统一基准']==ref['统一基准'] and cfg['执行器模型']==model
    clipped=np.any(abs(act[:,1:4]-act[:,4:7])>1e-8,axis=1)
    checks['实际限幅复算']=equal(np.clip(act[:,1:4],0.,limits),act[:,4:7])
    margin=limits-act[:,1:4]
    air=matrix(folder,'分部气动')
    expected=np.zeros((len(air),3))
    for j in np.flatnonzero((air[:,0]>=124.5)&(air[:,0]<=127.5)):
        expected[j]=moment(air[j,0],g['附加力矩'])
    checks['机体系独立力矩注入']=equal(air[:,-3:],expected)
    row.update(最小可用请求余量_牛=float(margin.min()),推力硬裁剪周期=int(clipped.sum()),
               首次推力裁剪物理秒=float(act[clipped,0][0]) if clipped.any() else None,
               位置P95_米=float(np.quantile(e,.95)),执行器上限_牛=limits.tolist(),
               工况附加力矩峰值_牛米=float(np.linalg.norm(air[:,-3:],axis=1).max()),
               缺测偏差均值_牛=float(delta.mean()) if use.any() else None)
    if g['版本']==14:
        f=matrix(folder,'测力预处理')
        stamps=np.rint(f[:,1]*100).astype(int)
        measured=np.linalg.norm(line[stamps,1:10].reshape(-1,3,3),axis=2)
        valid=np.isfinite(f[:,2:5])
        checks['滤波保持有效性']=np.array_equal(valid,np.isfinite(f[:,5:8]))
        checks['滤波与控制对齐']=equal(f[:n-4,0],t[4:]+.04) and equal(np.nan_to_num(f[:n-4,5:8]),raw[4:,3:6])
        row.update(高噪声滤波周期数=int(f[:,9].sum()),
                   原始测力RMSE_牛=rms((f[:,2:5]-measured)[valid]),
                   处理后测力RMSE_牛=rms((f[:,5:8]-measured)[valid]))
        if g['缺测'] and fault.any():
            diag=matrix(folder,'双侧动量')
            checks['创新重建匹配']=len(diag)==fault.sum() and equal(diag[:,0],t[fault]) and equal(
                diag[:,8],entry[fault,4]) and equal(diag[use[fault],9],entry[use,3])
            sample=np.rint(diag[:,0]*100).astype(int)
            z=np.linalg.norm(line[sample,4:7],axis=1)
            row.update(飞机侧RMSE_牛=rms(diag[:,2]-z),瞬时角动量RMSE_牛=rms(diag[:,3]-z),
                       平均角动量权重=float(diag[:,4].mean()))
            w=matrix(folder,'廊道扰动与几何检查',range(7))
            states=matrix(folder,'原生物理状态',range(12))
            grid=np.rint((w[:,0]+2)*100).astype(int)
            _,iw,idg=np.intersect1d(grid,sample-10,return_indices=True)
            if len(iw):
                checks['力矩时标']=equal(states[iw,1],w[iw,0]+2)
                R=Rotation.from_quat(states[iw][:,[9,10,11,8]])
                diff=diag[idg,5:8]-R.apply(w[iw,4:7])
                row.update(外矩估计向量RMSE_牛米=rms(np.linalg.norm(diff,axis=1)),力矩核对样本=len(iw))
    # t is source physical time. Position is recorded on mission time after 2 s warmup.
    phases=[]
    for phase,start,stop in [('失效前',0.,125.04),('缺测接收期',125.04,127.04),
                             ('恢复后五秒',127.04,132.04),('后续航段',132.04,np.inf)]:
        sel=(x[:,0]>=start)&(x[:,0]<stop)
        control=(act[:,0]-2>=start)&(act[:,0]-2<stop)
        phases.append(dict(工况=g['名称'],阶段=phase,采样数=int(sel.sum()),
             位置峰值_米=max(e[sel],default=None),最小请求余量_牛=margin[control].min() if control.any() else None))
    checks['真值时钟']=np.allclose(t[use],line[np.rint(t[use]*100).astype(int),0],atol=1e-8,rtol=0.)
    checks['仅第二绳失效时重建']=np.all(fault[use]) and np.all(entry[:,2][~use]==0)
    checks['复核不符项']='、'.join(k for k,v in checks.items() if k not in ('工况','复核通过','复核不符项') and not v)
    checks['复核通过']=not checks['复核不符项']
    row.update(组别=g['名称'].split('_')[0],版本=g['版本'],复核通过=checks['复核通过'],
               通过=bool(row['通过'] and checks['复核通过'] and not clipped.any() and row['硬裁剪周期数']==0),重建占计划比例=float(use.sum()/200) if g['缺测'] else None,
               缺测辅助有效周期数=int(np.sum(fault & (entry[:,5]>0))),
               拒绝残差超限周期数=int(np.sum(fault & (entry[:,4]>12.))),
               重建记录摘要=digest(folder/'单绳重建.csv'))
    print(g['名称'],row['通过'],row['位置峰值_米'],row['重建周期数'],checks['复核不符项'],flush=True)
    return row,checks,phases



def power_check():
    """Necessary condition at fixed trajectory, never used by flight control."""
    p,=(previous.DATA/'无附加误差_E13').glob('第*')
    U=matrix(p,'执行器请求与实际')
    X=matrix(p,'原生物理状态',range(54))
    bodies=X[:,2:].reshape(-1,4,13)
    R=Rotation.from_quat(bodies[:,1:,[7,8,9,6]].reshape(-1,4)).as_matrix().reshape(-1,3,3,3)
    axis=R[:,:,:,2]
    stamp=np.rint(X[:,1]*100).astype(int)
    if not np.allclose(U[stamp,0],X[:,1],atol=1e-8,rtol=0.):raise ValueError('状态时钟不一致')
    # The next interval is driven by the actuator output logged at t.
    thrust=np.sum(axis*U[stamp,7:10,None],axis=1)
    needed=np.linalg.norm(thrust,axis=1)
    cap=931.95*.85
    uniform=3*cap
    valid=X[:,0]>=0.
    j=int(np.argmax(needed))
    status=dict(健康参考=str(p.relative_to(ROOT.parent)),衰减后单机上限=cap,
                任意未知机号免裁剪共同总上界=uniform,真实单台故障总预算=cap+2*931.95,
                总重力=240*9.81,全竖直净加速度上界=(uniform-240*9.81)/240.,
                复现原合推力所需峰值=float(needed[j]),峰值任务秒=float(X[j,0]),
                原记录中超过共同总预算帧=int(np.sum((needed>uniform)&valid)),运输采样帧=int(valid.sum()),
                原轨迹瞬时最差缺口=float(needed[j]-uniform),未知机号分析=[])
    for i in (1,2,3):
        folder,=(DATA/groups[i+10]['名称']).glob('第*')
        B=matrix(folder,'执行器请求与实际')
        hit=np.flatnonzero(B[:,i]>cap+1.e-8)
        if not len(hit):raise ValueError('未触限')
        t=int(hit[0])
        status['未知机号分析'].append(dict(机号=i,首次裁剪物理秒=float(B[t,0]),首次请求=float(B[t,i]),
            三机请求直至首次裁剪逐值一致=bool(np.array_equal(U[:t+1,1:4],B[:t+1,1:4])),
            首次裁剪前执行逐值一致=bool(np.array_equal(U[:t,7:10],B[:t,7:10]))))
    (OUT/'单机衰减可辨识性.json').write_text(json.dumps(status,ensure_ascii=False,indent=2),encoding='utf8')
    return X[:,0],needed,uniform


def plot(rows,old):
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','Noto Sans CJK SC','DejaVu Sans'],
                         'axes.unicode_minus':False,'font.size':10})
    fig,axes=plt.subplots(2,1,figsize=(11,7),layout='constrained')
    labels=['无附加误差','角速噪声','惯量偏差','组合甲','组合乙','平行 +10','组合 −10','正交 +15']
    first=[old[i] for i in (4,0,1,2,3)]+[rows[i] for i in (0,1,15)]
    second=[rows[i] for i in (3,4,5,6,7,8,9,14)]
    ticks=np.arange(len(labels))
    for axis,k,fmt,unit in zip(axes,['重建RMSE_牛','位置峰值_米'],['%.2f','%.3f'],['张力 RMSE（牛）','位置峰值（米）']):
        for j,series in enumerate([first,second]):
            vals=[float(r[k]) if r[k] not in ('',None) else 0. for r in series]
            bars=axis.bar(ticks+(j-.5)*.39,vals,.38,color=['#8A7066','#00756B'][j],label=['E13','E14'][j])
            axis.bar_label(bars,labels=[fmt%v if v else '无估计' for v in vals],padding=3,fontsize=9,
                           bbox=dict(facecolor='white',edgecolor='none',pad=.25))
        axis.set(ylabel=unit,xticks=ticks,xticklabels=labels)
        axis.grid(axis='y',alpha=.2)
        axis.margins(y=.25)
        axis.set_axisbelow(True)
    axes[0].legend(ncol=2,loc='upper left',frameon=False)
    axes[1].axhline(.5,color='#953D30',ls='--',lw=1)
    fig.suptitle('第二绳测力中断 2 秒  |  上图仅计采纳帧，下图含中止前峰值',fontsize=14)
    fig.savefig(OUT/'张力与位置.png',dpi=150)
    plt.close(fig)
    t,needed,cap=power_check()
    fig,(ax,bx)=plt.subplots(2,1,figsize=(11,6.5),layout='constrained')
    ax.plot(t,needed,color='#116C78',lw=1.2,label='复现原健康航程所需合推力')
    ax.axhline(cap,color='#A03B22',ls='--',label='未知衰减机号的共同上界')
    ax.set(xlim=(0,t[-1]),ylabel='三机合推力模（牛）',xlabel='任务时间（秒）')
    ax.legend(ncol=2,loc='upper left',frameon=False)
    for i in [11,12,13]:
        p=ROOT.parent/rows[i]['原始记录']
        a=matrix(p,'执行器请求与实际')[:200]
        bx.plot(a[:,0],a[:,i-10],label=f'{i-10} 号机衰减时该机请求',lw=1.1)
    bx.axhline(cap/3,color='#A03B22',ls='--',label='衰减后单机上限')
    bx.set(xlim=(0,2),ylabel='请求推力（牛）',xlabel='预热物理时间（秒）')
    bx.legend(ncol=4,loc='upper center',frameon=False,fontsize=9)
    bx.margins(y=.28)
    for q in (ax,bx):q.grid(alpha=.14)
    fig.suptitle('单机衰减 15%  |  仅靠原有测量，首次触限前无法分辨机号',fontsize=14)
    fig.savefig(OUT/'动力边界.png',dpi=150)
    plt.close(fig)


def main():
    lock=read(OUT,'试验配置和摘要')
    if groups!=lock['分组'] or any(digest(ROOT/k)!=v for k,v in lock['本地源码'].items()):
        raise ValueError('配置或源码有变动')
    rows,checks,phases=[],[],[]
    for i,g in enumerate(groups):
        r,c,ph=audit(i)
        rows.append(r)
        checks.append(c)
        phases.extend(ph)
    save(OUT/'逐次试验.csv',rows)
    save(OUT/'复核记录.csv',checks)
    save(OUT/'分段误差.csv',phases)
    with (previous.OUT/'对照验收.csv').open(encoding='utf-8-sig') as f:
        old=list(csv.DictReader(f))[2::3]
    for r in old:
        path=ROOT.parent/r['原始记录']
        if digest(path/'单绳重建.csv')!=r['重建记录摘要'] or digest(path/'中文采样数据.csv')!=r['状态与参考SHA256']:
            raise ValueError('原参考记录变更')
    plot(rows,old)
    links=['[{}](../../{}/山地运输回放.html)'.format(r['名称'],Path(r['原始记录']).as_posix()) for r in rows]
    (OUT/'回放索引.md').write_text('# 16 次试验回放\n\n'+'\n\n'.join(links)+'\n',encoding='utf8')
    if not all(q['复核通过'] for q in checks):raise ValueError('复核记录存在异常')


if __name__=='__main__':main()
