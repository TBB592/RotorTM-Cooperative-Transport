"""Audit raw traces offline. No truth or experimental schedule enters the controller."""
import argparse
import csv
import sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
import project_paths
from blind_report import DATA,read,digest,evaluate,write_replay,plt
from week2_trials import TRIALS,CURRENT,KIND

BASE=DATA.parent/KIND
PREV=DATA.parent/'阶段核验_20261214'
OUT=ROOT.parent/'报告/第二周测力与抗扰_20261214'
norm=np.linalg.norm


def matrix(folder,name,cols=None):
    with (folder/(name+'.csv')).open(encoding='utf-8-sig') as f:
        return np.loadtxt(f,skiprows=1,delimiter=',',usecols=cols,ndmin=2)


def mixed(folder,name,strings):
    with (folder/(name+'.csv')).open(encoding='utf-8-sig') as f:
        rows=csv.reader(f)
        next(rows)
        numeric,labels=[],[]
        for row in rows:
            labels.append([row[i] for i in strings])
            for i in strings:
                row[i]='0'
            numeric.append(row)
    return np.array(numeric,float),np.array(labels)


def write(name,rows):
    keys=list(dict.fromkeys(k for row in rows for k in row))
    with (OUT/(name+'.csv')).open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)


def rms(x):
    return np.sqrt(np.mean(x*x)) if x.size else None


def audit(f):
    name=f.parent.name
    cfg=read(f,'初始参数与来源')
    settings=cfg['研究实验配置']
    cell=settings['标量测力']
    gate=settings['未知扰动控制']
    vector=gate['组']=='G'
    lag=round(cell['时延_秒']*100)
    delay=max(lag,round(settings['通信时延_秒']*100))
    log,status=mixed(f,'未知扰动反馈',[9])
    status=status.ravel()
    new=(f/'测力闭环诊断.csv').exists()
    if new:
        h,reasons=mixed(f,'测力闭环诊断',[1,2,3])
    else:
        h=np.zeros((len(log),25))
    line=matrix(f,'挂点测力反馈')
    counts=np.arange(len(log))
    good=log[:,6:9].astype(bool)
    synchronized=counts>=delay
    source=(counts-delay)*.01
    expected=np.full(good.shape,'正常',dtype='U10')
    expected[~synchronized]='未同步或过期'
    for field,label in [('丢包区间','丢包'),('失效区间','通道失效')]:
        for i,start,end in cell.get(field,[]):
            expected[(source>=start)&(source<end),i-1]=label
    healthy=good.all(axis=1)
    width=round(gate['观测窗_秒']*100)+1
    streak=np.minimum(width,counts-np.maximum.accumulate(np.where(healthy,-1,counts)))
    valid=status=='有效'
    checks={
        '源码留档':all(digest(f/'控制源码快照'/k)==v for k,v in cfg['外部控制源码SHA256'].items()),
        '上游固定':read(f,'结果摘要')['上游源码未改变'],
        '时间对齐':np.allclose(log[:,0]+2,counts*.01,rtol=0,atol=1e-8)
        and np.isnan(log[:delay,1:3]).all()
        and np.allclose(log[delay:,1],source[delay:],rtol=0,atol=1e-8)
        and np.allclose(log[delay:,2],source[delay:]+lag*.01,rtol=0,atol=1e-8)
        and np.all(log[delay:,2]<=log[delay:,0]+2+1e-8),
        '逐绳有效':np.array_equal(good,expected=='正常'),
        '连续满窗':np.array_equal(valid,streak==width) and np.isnan(log[~valid,10:16]).all(),
        '限速退出':np.allclose(norm(log[1:,16:19],axis=1)[~valid[1:]],
                            np.maximum(0,norm(log[:-1,16:19],axis=1)-1.8)[~valid[1:]],atol=1e-8,rtol=0),
        '补偿变化限幅':norm(np.diff(log[:,16:19],axis=0),axis=1).max()<=2.4+1e-8,
    }
    if new:
        span=np.array([np.ptp(v[ok]) if ok.sum()>1 else 0. for v,ok in zip(log[:,3:6],good)])
        trim=h[:,14:17]
        checks.update(逐绳原因=np.array_equal(reasons,expected),历史长度=np.array_equal(h[:,4],streak),
            有效极差=np.allclose(h[:,23],span),失效反馈退出=np.allclose(trim[1:][~good[1:]],
            (trim[:-1]-np.clip(trim[:-1],-1,1))[~good[1:]],atol=1e-8,rtol=0),
            外推保护=norm(h[:,17:20],axis=1).max()<=18+1e-8 and not np.any(h[~valid,17:20]))
    # Separate reconstruction from raw 20 Hz plant state and the frozen measurement RNG.
    native=matrix(f,'原生物理状态',range(54))
    ids=np.rint(native[:,1]*100).astype(int)
    take=(ids+delay<len(log))&(ids>=200)
    ids=ids[take]
    rx=ids+delay
    state=native[take,2:].reshape(-1,4,13)
    rot=Rotation.from_quat(state[:,0,[7,8,9,6]]).as_matrix()
    arms=np.array(cfg['统一基准']['吊点_米'])
    rel=state[:,1:,:3]-state[:,:1,:3]-np.einsum('nij,kj->nki',rot,arms)
    q=rel/norm(rel,axis=2,keepdims=True)
    assert settings['姿态标准差_度']==settings['角速度标准差_弧度每秒']==0
    noise=np.random.default_rng(cfg['随机种子']).standard_normal((len(line),4,2,3))[ids,:,0]*settings['位置标准差_米']
    delayed=rel+noise[:,1:]-noise[:,:1]
    measured=delayed/norm(delayed,axis=2,keepdims=True)
    dq=None
    if new:
        dq=abs(h[rx,5:14].reshape(-1,3,3)-measured).max()
        checks['含噪绳向复算']=dq<1e-7
    truth=line[ids,1:10].reshape(-1,3,3)
    clean=np.sum(truth*q,axis=2)
    ok=good[rx]
    tension=log[rx,3:6]
    if vector:
        calculated=line[ids,10:19].reshape(-1,3,3)
        ref=norm(calculated,axis=2)
    else:
        rng=np.random.default_rng(cfg['随机种子']+310000)
        additive=np.empty((len(line),3))
        for j in range(len(line)):
            additive[j]=rng.normal(0,cell['噪声_牛'],3)
            rng.random(3)
        ref=clean+cell['偏置_牛']+additive[ids]
        calculated=measured*tension[:,:,None]
    diff=abs(tension-ref)[ok].max()
    checks['张力复算']=diff<1e-6
    direction=calculated[ok]/norm(calculated[ok],axis=1,keepdims=True)
    angle=np.degrees(np.arccos(np.clip((direction*q[ok]).sum(axis=1),-1,1)))
    events=(~healthy)&synchronized
    event_range={}
    if events.any():
        ends=np.where(events)[0]
        after=np.where(valid&(counts>ends[-1]))[0]
        checks['重新满窗']=len(after)>0 and after[0]-ends[-1]==width
        missing=(~valid[1:]) & (log[1:,0]>=0)
        d=np.diff(norm(h[:,20:23],axis=1))
        inactive_growth=int(np.sum(d[missing]>1e-9))
        checks['编队无续增']=inactive_growth==0
        checks['编队退出律']=np.allclose(h[1:,20:23][missing],
            np.exp(-.01/gate['编队滤波_秒'])*h[:-1,20:23][missing],rtol=0,atol=1e-8)
        event_range=dict(退出期编队续增帧=inactive_growth,退出期最大单步续增_牛=max(0,d[missing].max()),首个异常_秒=log[ends[0],0],末个异常_秒=log[ends[-1],0],
                         重新有效_秒=log[after[0],0] if len(after) else None,
                         故障前补偿_牛=norm(log[ends[0]-1,16:19]),故障末补偿_牛=norm(log[ends[-1],16:19]))
    sensors=dict(工况=name,复算通过=bool(all(checks.values())),不符项='、'.join(k for k,v in checks.items() if not v),
                 本轮诊断=new,控制帧=len(log),异常帧=events.sum(),异常通道帧=(~good[synchronized]).sum(),
                 有效复算绳次=ok.sum(),张力复算最大差_牛=diff,绳向分量复算最大差=dq,
                 张力RMSE_牛=rms((tension-clean)[ok]),方向RMSE_度=rms(angle),方向峰值_度=angle.max(),
                 三维力RMSE_牛=rms(norm((calculated-truth)[ok],axis=1)),**event_range,**checks)
    return sensors,log,h,valid


def paired_input(f,log,h,valid):
    # On the E5 flight the E3 endpoint observer can be reconstructed exactly
    # whenever both velocity endpoints coincide with stored states. First
    # validate this reconstruction against the E3 flight's own observer.
    cfg=read(f,'初始参数与来源')
    settings=cfg['研究实验配置']
    gate=settings['未知扰动控制']
    if gate['组']!='E' or not (f/'测力闭环诊断.csv').exists():
        return []
    states=matrix(f,'原生物理状态',range(8))
    ids=np.rint(states[:,1]*100).astype(int)
    n=round(gate['观测窗_秒']*100)
    d=round(max(settings['通信时延_秒'],settings['标量测力']['时延_秒'])*100)
    rx=ids+d
    active=(ids>=200+n)&(rx<len(log))
    end=rx[active]
    end=end[valid[end]]
    start=end-n
    noise=np.random.default_rng(cfg['随机种子']).standard_normal((len(log),4,2,3))[:,0,1]
    velocity=np.full((len(log),3),np.nan)
    recorded=ids<len(log)
    velocity[ids[recorded]]=states[recorded,5:8]+settings['速度标准差_米每秒']*noise[ids[recorded]]
    q=h[:,5:14].reshape(-1,3,3)
    ropes=np.einsum('ijk,ij->ik',q,log[:,3:6])
    cumulative=np.cumsum(np.nan_to_num(ropes),axis=0)
    e3=cfg['控制器估计载荷质量_千克']*((velocity[end-d]-velocity[start-d])/(n*.01)+[0,0,9.81])
    e3-=(cumulative[end]-cumulative[start])/n
    t=log[end,0]
    assert np.all(np.isfinite(e3))
    if gate['版本']==3:
        np.testing.assert_allclose(e3,log[end,10:13],rtol=0,atol=1.e-7)
    force=matrix(f,'廊道扰动与几何检查',range(4))
    air=matrix(f,'分部气动',range(4))
    truth=np.column_stack([np.interp(t,force[:,0],z) for z in force[:,1:].T])
    wind=np.interp(t,air[:,0],norm(air[:,1:],axis=1))>.1
    rows=[]
    for phase,sel in [('有风',wind),('静风段',~wind)]:
        sel=sel&(t<=force[-1,0])
        if not sel.any():
            continue
        base=norm(e3[sel]-truth[sel],axis=1)
        raw=log[end[sel],10:13]-truth[sel]
        newer=gate['版本'] in (5,6)
        rows.append(dict(记录=f.parent.name,区段=phase,同输入帧数=sel.sum(),
            端点法RMSE_牛=rms(base),回归法RMSE_牛=rms(norm(raw,axis=1)) if newer else None,
            回归加外推RMSE_牛=rms(norm(raw+h[end[sel],17:20],axis=1)) if gate['版本']==5 else None,
            端点复算最大差_牛=None if newer else np.max(abs(e3[sel]-log[end[sel],10:13]))))
    return rows


def metrics(f,log,h,valid):
    name=f.parent.name
    air=matrix(f,'分部气动',range(4))
    a=matrix(f,'廊道扰动与几何检查',range(4))
    x=matrix(f,'中文采样数据')
    wind=norm(air[:,1:4],axis=1)
    t=x[:,0]
    err=norm(x[:,1:4]-x[:,4:7],axis=1)
    v=x[:,15:18]
    speed=norm(v,axis=1)
    turn=abs(v[:,0]*np.gradient(v[:,1],t)-v[:,1]*np.gradient(v[:,0],t))/np.maximum(1e-6,norm(v[:,:2],axis=1)**2)
    moving=np.flatnonzero(speed>.05)
    windows={
        '起步':(t>=t[moving[0]])&(t<t[moving[0]]+5),
        '制动':(t<=t[moving[-1]])&(t>t[moving[-1]]-5),
        '转弯':(norm(v[:,:2],axis=1)>.3)&(turn>.03),
        '风廊':np.interp(t,air[:,0],wind)>.1,
        '终点悬停':(t>t[-1]-3)&(speed<.01)}
    phases=[]
    for title,keep in windows.items():
        if not keep.any():
            continue
        ix=np.rint((t[keep]+2)*100).astype(int)
        phases.append(dict(工况=name,区段=title,样本数=keep.sum(),首帧_秒=t[keep][0],末帧_秒=t[keep][-1],
            位置峰值_米=err[keep].max(),位置RMSE_米=rms(err[keep]),载荷倾角峰值_度=x[keep,7].max(),
            实际速度峰值_米每秒=norm(x[keep,12:15],axis=1).max(),分配增量最大绝对值_牛=abs(log[ix,19:22]).max()))
    # Compare with truth on the native 20 Hz output grid at action time, never before arrival.
    k=np.rint((a[:,0]+2)*100).astype(int)
    take=(a[:,0]>=0)&(k<len(log))
    k=k[take]
    truth=a[take,1:4]
    current=a[take,0]
    assert np.allclose(current,log[k,0],atol=1e-8,rtol=0)
    active=np.interp(current,air[:,0],wind)>.1
    obs=[]
    for tag,m in [('全程',valid[k]),('有风',valid[k]&active),('静风段',valid[k]&~active)]:
        if not m.any():
            continue
        j=k[m]
        diff=log[j,10:13]-truth[m]
        extra=log[j,16:19]
        e=log[j,13:16]+extra-truth[m]
        diag=(f/'测力闭环诊断.csv').exists()
        obs.append(dict(工况=name,区段=tag,可用帧=m.sum(),全程未满窗或异常帧=(~valid[k]).sum(),
            原始估计RMSE_牛=rms(norm(diff,axis=1)),
            外推后RMSE_牛=rms(norm(diff+h[j,17:20],axis=1)) if diag else None,
            静风阻力加附加补偿RMSE_牛=rms(norm(e,axis=1)),
            静风阻力加编队补偿RMSE_牛=rms(norm(log[j,13:16]+h[j,20:23]-truth[m],axis=1)) if diag else None,
            附加补偿RMS_牛=rms(norm(extra,axis=1)),附加补偿峰值_牛=norm(extra,axis=1).max()))
    return phases,obs,(t,err,log[:,0],norm(log[:,16:19],axis=1),h[:,4],log[:,7],norm(h[:,20:23],axis=1))


def filter_probe(f,log,h,valid):
    # Counterfactual read-only replay, with no change in plant state or tracking.
    from scipy.signal import lfilter
    from constrained_allocation import wrench_matrix
    if f.parent.name not in {'标量风廊','标量复核','回归风廊','回归复核','纯回归风廊','纯回归复核'}:
        return []
    cfg=read(f,'初始参数与来源')
    profile=ROOT/'参数设置'/cfg['研究实验配置']['重载基准']
    params=read(profile.parent,profile.stem)
    cap=.86*params['控制约束']['合力变化率上限_牛每秒']
    rho=np.array(cfg['统一基准']['吊点_米']).T
    p=np.linalg.pinv(wrench_matrix(np.eye(3),rho))[:,:3]
    a=matrix(f,'廊道扰动与几何检查',range(4))
    air=matrix(f,'分部气动',range(4))
    wind=norm(air[:,1:],axis=1)
    k=np.rint((a[:,0]+2)*100).astype(int)
    take=(a[:,0]>=0)&(k<len(log))&(np.interp(a[:,0],air[:,0],wind)>.1)
    k=k[take]
    during=(np.interp(log[:,0],air[:,0],wind)>.1)&(log[:,0]>=0)
    assert valid[during].all()
    result=[]
    for tau in (.65,.45,.30,.15):
        alpha=-np.expm1(-.01/tau)
        steer=lfilter([alpha],[1.,alpha-1.],log[:,16:19],axis=0)
        if tau==.65:
            np.testing.assert_allclose(steer,h[:,20:23],atol=1e-8,rtol=0)
        diff=log[k,13:16]+steer[k]-a[take,1:4]
        rate=np.diff(steer,axis=0)@p.T/.01
        highest=norm(rate.reshape(-1,3,3),axis=2).max(axis=1)[during[1:]]
        result.append(dict(工况=f.parent.name,编队时间常数_秒=tau,
            静风阻力加编队补偿RMSE_牛=rms(norm(diff,axis=1)),单绳修正向量速率峰值_牛每秒=highest.max(),
            每绳基础变化率预算_牛每秒=cap,超预算帧占比=np.mean(highest>cap),风区参考帧=len(highest)))
    return result


def plots(traces):
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','Noto Sans CJK JP','DejaVu Sans'],
                         'axes.unicode_minus':False,'font.size':10})
    fig,axes=plt.subplots(2,1,figsize=(10,6.5),layout='constrained')
    for name,c in [('标量风廊','#455264'),('回归风廊','#0b857e'),('纯回归风廊','#6943a0'),('退出复验短时丢包','#d48220'),('退出复验单绳失效','#bf414e')]:
        t,e,s,u,_,_,_=traces[name]
        axes[0].plot(t,e,label=name,color=c,lw=1.5)
        axes[1].plot(s,u,label=name,color=c,lw=1.5)
    axes[0].axhline(.5,ls='--',color='gray',label='位置上限')
    axes[0].set(ylabel='载荷与参考的距离（米）',title='普通风廊局部放大   |   相同开发种子，按任务时间对齐')
    axes[1].set(xlabel='任务时间（秒）',ylabel='附加补偿模长（牛）')
    for ax in axes:
        ax.set_xlim(119,138)
        ax.grid(alpha=.25)
    axes[0].legend(ncol=3,fontsize=9,loc="upper right")
    fig.savefig(OUT/'风廊跟踪与补偿.png',dpi=175)
    plt.close(fig)
    fig,axes=plt.subplots(2,2,figsize=(11,6),layout='constrained',sharex='col')
    for col,name in enumerate(['退出复验短时丢包','退出复验单绳失效']):
        _,_,s,u,h,ok,steer=traces[name]
        ax,bx=axes[:,col]
        for a in (ax,bx):
            a.fill_between(s,0,1,where=ok==0,transform=a.get_xaxis_transform(),color='#d85548',alpha=.13)
            a.set_xlim(123.5,128)
            a.grid(alpha=.25)
        ax.plot(s,h,color='#21749a')
        ax.set(title=name+'（浅红色为测力中断）',ylabel='连续有效样本数')
        bx.plot(s,u,label='附加补偿',color='#c84f31')
        bx.plot(s,steer,label='滤波后编队修正',color='#0f827e')
        bx.set(xlabel='任务时间（秒，局部放大）',ylabel='力的模长（牛）')
        bx.legend()
    fig.savefig(OUT/'故障退出与重建.png',dpi=175)
    plt.close(fig)


def index(rows,checks):
    lines=['# 三机吊运原始记录与回放','',
           '位置与绳向为实际相对参考的峰值。时间含终点保持，不含预热。退出修正前的两组失败和历史记录单独标记。','',
           '|工况|来源|测量种子|时间 s|位置 m|绳向 °|最小机距 m|最低拉力 N|硬裁剪帧|接口复算|整航线|资料|',
           '|---|---|---:|---:|---:|---:|---:|---:|---:|---|---|---|']
    import os
    for r,c in zip(rows,checks):
        d=Path(os.path.relpath(ROOT.parent/r['原始数据'],OUT)).as_posix()
        links=f"[回放]({d}/山地运输回放.html) · [配置]({d}/初始参数与来源.json) · [原始数据]({d}/未知扰动反馈.csv)"
        cols=[r['工况'],r['来源'],r['测量种子'],f"{r['时间_秒']:.2f}",f"{r['位置峰值_米']:.4f}",
              f"{r['绳向误差峰值_度']:.2f}",f"{r['最小间距_米']:.3f}",f"{r['张力下限_牛']:.2f}",
              r['硬裁剪周期数'],c['不符项'] or ('通过' if c['本轮诊断'] else '部分复算'),
              '通过' if r['通过'] else (r['失败项'] or r['异常'] or '未通过'),links]
        lines.append('|'+'|'.join(map(str,cols))+'|')
    (OUT/'仿真与回放.md').write_text('\n'.join(lines)+'\n',encoding='utf8')


def main():
    global OUT
    cli=argparse.ArgumentParser()
    cli.add_argument('--latest',action='store_true',help='另存各工况最新完整记录的复算表')
    args=cli.parse_args()
    if args.latest:
        OUT=OUT/'最新复算'
    OUT.mkdir(exist_ok=True,parents=True)
    sensors,summary,phases,obs,trace=[],[],[],[],{}
    matched=[]
    probes=[]
    names=CURRENT if args.latest else TRIALS
    for name in [*names,'G3三维','E3复核','E3标准']:
        base=BASE if name in TRIALS else PREV
        if args.latest and name in TRIALS:
            f=sorted((base/name).glob('第*次*'))[-1]
        else:
            f=next((base/name).glob('第0001次*'))
        info,log,h,valid=audit(f)
        if name in TRIALS and not info['本轮诊断']:
            raise RuntimeError('诊断缺失 '+name)
        row,_=evaluate(f)
        row['参数SHA256']=digest(f/'初始参数与来源.json')
        row['原始数据']=str(f.relative_to(ROOT.parent))
        row['来源']=('本轮' if name in CURRENT else '本轮退出修正前') if name in TRIALS else '历史配对'
        row['控制源码SHA256']=digest(f/'控制源码快照/blind_transport.py')
        row['测量种子']=read(f,'初始参数与来源')['随机种子']
        row['均匀历史窗误差RMSE_牛']=row.pop('外力估计RMSE_牛')
        matched.extend(paired_input(f,log,h,valid))
        probes.extend(filter_probe(f,log,h,valid))
        seg,observer,trace[name]=metrics(f,log,h,valid)
        sensors.append(info)
        summary.append(row)
        phases.extend(seg)
        obs.extend(observer)
        print(name,info['复算通过'],info['不符项'],row['通过'],row['位置峰值_米'],row['失败项'],flush=True)
        if name in TRIALS and not (f/'山地运输回放.html').exists():
            write_replay(f)
    write('同输入观测对照',matched)
    write('补偿带宽离线复算',probes)
    write('接口复算',sensors)
    write('整航线验收',summary)
    write('机动分段',phases)
    write('当前时刻估计误差',obs)
    index(summary,sensors)
    plots(trace)
    if not all(x['复算通过'] for x in sensors if x['工况'] in CURRENT):
        raise SystemExit('存在接口复算不符项')


if __name__=='__main__':
    main()
