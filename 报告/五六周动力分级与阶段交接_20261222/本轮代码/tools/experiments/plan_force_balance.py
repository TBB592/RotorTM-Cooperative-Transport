"""Offline Newton balance. No response, wind or trajectory truth enters the policy."""
import numpy as np
from plan_allocation_evidence import table,align,targets
norm=np.linalg.norm
M=45.
WEIGHT=np.array([0.,0.,441.45])


def decompose(force,goal):
    """Symmetric product difference: d(Tq) = mean(q)*dT + mean(T)*dq."""
    T=norm(force,axis=-1,keepdims=True)
    target=norm(goal,axis=-1,keepdims=True)
    if min(T.min(),target.min())<=.5:
        raise ValueError('只对持续张紧的三绳运行分解')
    q=force/T
    axis=goal/target
    scalar=(T-target)*.5*(q+axis)
    direction=(q-axis)*.5*(T+target)
    np.testing.assert_allclose(scalar+direction,force-goal,rtol=0.,atol=1.e-9)
    return scalar.sum(axis=1),direction.sum(axis=1)


def integrate(t,f):
    # Exact kernel integral of the linear interpolant over each measured interval.
    h=np.diff(t)
    a=t[-1]-t[:-1]
    return ((h*(a/2.-h/6.))@f[:-1]+(h*(a/2.-h/3.))@f[1:])/M


def series(p):
    x=table(p,'中文采样数据')
    t=x[:,0]
    np.testing.assert_allclose(np.diff(t),.05,atol=1.e-7,rtol=0.)
    q=align(t,table(p,'绳索几何状态'))[:,1:].reshape(-1,3,6)[:,:,:3]
    diag=align(t,table(p,'控制误差诊断'))
    obs=align(t,table(p,'未知扰动反馈',[0,3,4,5,6,7,8,19,20,21]))
    trim=align(t,table(p,'测力闭环诊断',[0,14,15,16]))
    valid,goal=targets(q,diag,obs,trim)
    if not valid.all():raise ValueError('标量缺失，拒绝反推分配目标')
    f=table(p,'挂点测力反馈',range(10))
    force=align(t+2.,f)[:,1:].reshape(-1,3,3)
    np.testing.assert_allclose(force,norm(force,axis=2,keepdims=True)*q,rtol=0.,atol=2.e-5)
    # Check once per sample that the logged command does not exceed its slew budget.
    max_rate=norm(np.diff(goal,axis=0),axis=2)/.05
    assert max_rate.max()<=25.+1.e-5
    air=align(t,table(p,'分部气动'))[:,43:64].reshape(-1,7,3)
    external=air[:,0]+.5*air[:,4:].sum(axis=1)
    # Cross-check force construction against the direct world force record.
    np.testing.assert_allclose(external,align(t,table(p,'廊道扰动与几何检查',range(4)))[:,1:],
                               rtol=0.,atol=1.e-5)
    err=x[:,1:4]-x[:,4:7]
    net=force.sum(axis=1)
    asked=goal.sum(axis=1)
    scalar,direction=decompose(force,goal)
    return t,x,err,net,asked,external,scalar,direction,max_rate


def stages(p,t,x,asked,external,model):
    """Separate command stages; outputs are accounting terms, not causal effects."""
    route,team=model
    np.testing.assert_allclose(route.path(t),x[:,4:7],rtol=0.,atol=1.e-6)
    np.testing.assert_allclose(route.path(t,1),x[:,15:18],rtol=0.,atol=1.e-6)
    cfg=meta_config(p)
    gain=cfg['余量控制']['前馈']
    assert gain==1.1 and cfg['参考秒']==251.
    log=align(t,table(p,'未知扰动反馈',[0,16,17,18,19,20,21,24,25]))
    np.testing.assert_allclose(log[:,7:9],1.,atol=1.e-8,rtol=0.)
    steer=align(t,table(p,'测力闭环诊断',[0,20,21,22]))[:,1:]
    diag=align(t,table(p,'控制误差诊断'))
    toward=-diag[:,4:34].reshape(-1,3,10)[:,:,7:10]
    axial=(toward*log[:,4:7,None]).sum(axis=1)
    base=asked-axial
    nominal=team.nominal(t)+team.static.sum(axis=0)
    # Before/after slow steering; the nominal preload has zero resultant.
    rapid=nominal-gain*log[:,1:4]
    smooth=nominal-gain*steer
    parts=(rapid+external-WEIGHT,smooth-rapid,base-smooth,axial)
    np.testing.assert_allclose(sum(parts),asked+external-WEIGHT,rtol=0.,atol=1.e-8)
    return parts


def meta_config(p):
    from plan_allocation_evidence import meta
    return meta(p,'初始参数与来源')['研究实验配置']['未知扰动控制']


def model_for_d():
    import sys
    if sys.platform=='win32':
        from local_offline import install
        install()
    from plan_timing import build
    _,route,team,_=build()
    return route,team


def account(p,seed,model):
    t,x,err,net,asked,external,scalar,direction,rate=series(p)
    parts=stages(p,t,x,asked,external,model)
    j=int(norm(err,axis=1).argmax())
    d=err[j]/norm(err[j])
    rows=[]
    for seconds in (.5,1.,2.):
        i=j-round(seconds/.05)
        if i<0:continue
        s=slice(i,j+1)
        def contrib(values):
            return integrate(t[s],values[s])
        first=seconds*(x[i,12:15]-x[i,15:18])
        ref=x[j,4:7]-x[i,4:7]-seconds*x[i,15:18]
        planned=contrib(asked+external-WEIGHT)-ref
        initial,filtered,slew,correction=(contrib(part) for part in parts)
        initial-=ref
        np.testing.assert_allclose(initial+filtered+slew+correction,planned,atol=1.e-8,rtol=0.)
        axial=contrib(scalar)
        angular=contrib(direction)
        change=err[j]-err[i]
        residual=change-first-planned-axial-angular
        rows.append(dict(风场=seed,峰值秒=t[j],回看秒=seconds,位置峰值米=norm(err[j]),
            起点投影米=err[i]@d,投影增量米=change@d,起点速度项米=first@d,
            名义与观测剩余项米=initial@d,编队滤波差米=filtered@d,
            基础绳力限速差米=slew@d,轴向分配修正米=correction@d,
            目标绳力与外力合计扣参考米=planned@d,拉力偏差贡献米=axial@d,
            绳向偏差贡献米=angular@d,实际与目标差合计米=(axial+angular)@d,
            采样残差投影米=residual@d,三维残差模米=norm(residual),
            目标变化率峰值牛每秒=rate[i:j].max(),
            实际沿峰值反向增强比例=np.mean((net[s]-asked[s])@d<0)))
    acceleration=np.gradient(x[:,15:18],t,axis=0)
    need=WEIGHT+M*acceleration-external
    trace=np.c_[t,err@d,norm(err,axis=1),external@d,asked@d,net@d,need@d,
                (net-need)@d,(net-asked)@d,scalar@d,direction@d]
    return rows,trace


def export(trials,out):
    from plan_allocation_evidence import save
    from centroid_report import plt
    rows=[]
    samples={}
    model=model_for_d()
    for seed,p in trials.items():
        items,z=account(p,seed,model)
        rows.extend(items)
        samples[seed]=z
        np.savetxt(out/f'{seed}受力时序.csv',z,delimiter=',',fmt='%.9g',encoding='utf-8-sig',
            comments='',header='任务秒,位置误差投影米,三维误差米,载荷气动力牛,分配目标合力牛,实际绳合力牛,参考所需绳合力牛,实际相对需求差牛,实际相对目标差牛,拉力大小差等效牛,绳向差等效牛')
    save(out/'沿峰值方向受力复算.csv',rows)
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False})
    fig,axs=plt.subplots(3,2,figsize=(12,8.5),sharex='col',layout='constrained')
    for col,seed in enumerate((7241,7246)):
        a=samples[seed]
        peak=a[a[:,2].argmax(),0]
        a=a[(a[:,0]>=peak-3.)&(a[:,0]<=peak+2.)]
        t=a[:,0]
        axs[0,col].plot(t,a[:,2],color='#153e62',label='三维位置误差')
        axs[0,col].axhline(.5,color='#b05338',ls='--',label='0.5 米门槛')
        axs[0,col].set(title=f'风场 {seed}',ylabel='距离（米）',ylim=(0.,1.))
        for k,key,color in [(6,'参考所需','#82878b'),(4,'分配目标','#d08028'),(5,'仿真实际','#00675b')]:
            axs[1,col].plot(t,a[:,k],color=color,label=key)
        axs[1,col].set_ylabel('绳合力投影（牛）')
        for k,key,color in [(8,'实际减目标','#155994'),(7,'实际减所需','#b05338')]:
            axs[2,col].plot(t,a[:,k],color=color,label=key)
        axs[2,col].axhline(0.,color='black',lw=.6)
        axs[2,col].set(xlabel='任务时间（秒）',ylabel='合力差投影（牛）')
        for ax in axs[:,col]:
            ax.axvline(peak,color='gray',ls=':')
            ax.grid(alpha=.2)
            ax.legend(fontsize=8,ncol=3)
    fig.suptitle('固定进度 D 组 · 各自位置峰值附近局部放大，合力按各自峰值误差方向投影')
    fig.savefig(out/'分配目标与实际受力.png',dpi=150)
    plt.close(fig)
