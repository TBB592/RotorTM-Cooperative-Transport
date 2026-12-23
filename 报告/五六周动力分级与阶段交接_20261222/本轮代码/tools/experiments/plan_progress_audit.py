"""Week 7 preflight: independent, causal reference checks on historical E logs."""
import numpy as np
from plan_grade_report import base,ROOT,OUT,meta,table,save,frozen,digest,check_actuator,first_time


def replay(t,goal,duration):
    """Exact previous-goal convention; rate, acceleration and jerk in progress coordinates."""
    if (t.shape!=goal.shape or not np.all(np.isfinite(goal)) or not (0<duration<=300)
        or not np.all((goal>0)&(goal<=1)) or abs(t[0]+2.)>1.e-8
        or not np.allclose(np.diff(t),.01,atol=1.e-8,rtol=0)):
        raise ValueError('进度日志不完整或目标越界')
    x=np.zeros((len(t),4))
    x[:,1]=1.
    s,v,a=0.,1.,0.
    for j in range(1,len(t)):
        if t[j]<=0:continue
        b=min(.10,max(-.10,.64*(goal[j-1]-v)-1.6*a))
        b=(min(.14,max(-.14,a+.01*b))-a)/.01
        s=min(duration,s+.01*v+.00005*a+(.01**3)*b/6.)
        if duration-s<1.e-8:s=duration
        v+=.01*a+.00005*b
        a+=.01*b
        x[j]=s,v,a,b
    return x

def audit_one(seed,original):
    job,src=base.spec(seed,'D')
    p=src.parent
    cfg=meta(p,'初始参数与来源')
    ref=frozen(seed)
    old=meta(ref,'初始参数与来源')
    for key in ('起始真实状态','上游源码SHA256','实际通信反馈','物理积分步_秒','控制周期_秒',
                '执行器模型','随机种子','实际生效参数','统一基准','控制增益生效值'):
        assert cfg[key]==old[key],key
    assert cfg['任务']['环境']==old['任务']['环境']
    for f in ('equilibrium.py','blind_transport.py','reserve_tracking.py','native_inner_force.py','actuator_dynamics.py'):
        assert digest(p/'控制源码快照'/f)==digest(ref/'控制源码快照'/f)
    b=cfg['研究实验配置']['未知扰动控制']
    assert b['组']=='E' and b['参考秒']==201 and b['版本']==10 and b['协同调速']==[5,65,.2]
    assert b['最大减速比例']==.68 and b['爬升参考限速']==.9 and '单绳容错' not in b
    assert job.case_config==old['研究实验配置']
    info=meta(p,'结果摘要')
    stage=meta(p,'阶段统一验收')
    a=table(p,'执行器请求与实际')
    check_actuator(a,cfg)
    x=table(p,'中文采样数据')
    tilt=np.degrees(np.arccos(np.clip(1.-2.*(x[:,25::18]**2+x[:,26::18]**2),-1.,1.)))
    guard=table(p,'廊道扰动与几何检查',[0,7])
    ok=bool(stage['通过'] and not info['异常'] and tilt.max()<=30. and not info['松紧切换事件数']
            and not guard[:,1].any() and stage['最小机间距离_米']>4.5 and x[-1,0]<=300.
            and (a[:,1:4]==a[:,4:7]).all() and (a[:,10:19]==a[:,19:28]).all())
    f=table(p,'未知扰动反馈',[0,1,2,6,7,8,16,17,18,22,23,24,25])
    t=f[:,0]
    active=t>=0.
    assert np.all(f[active,1]<=f[active,2]+1.e-8) and np.all(f[active,2]<=t[active]+2.+1.e-8)
    assert f[:4,3:6].sum()==0 and f[4:,3:6].all()
    state=replay(t,f[:,-1],201.)
    np.testing.assert_allclose(state[:,:2],f[:,10:12],atol=1.e-7,rtol=0.)
    assert state[:,1].min()>0 and (np.diff(state[:,0])>=-1.e-10).all()
    # Reconstruct original geometry rather than differencing position samples.
    s,v,acc,j=state.T
    k=np.arange(0,len(x))*5+200
    np.testing.assert_allclose(t[k],x[:,0],atol=1.e-7,rtol=0.)
    np.testing.assert_allclose(original(s[k]),x[:,4:7],atol=1.e-6,rtol=0.)
    d1,d2,d3=[original(s,n) for n in (1,2,3)]
    vel=d1*v[:,None]
    accref=d2*(v*v)[:,None]+d1*acc[:,None]
    jerk=d3*(v**3)[:,None]+3*d2*(acc*v)[:,None]+d1*j[:,None]
    top=np.array([np.linalg.norm(q,axis=1).max() for q in (vel,accref,jerk)])
    np.testing.assert_allclose(vel[k],x[:,15:18],rtol=0.,atol=1.e-6)
    np.testing.assert_allclose(top,cfg['任务']['重定时采样峰值'],rtol=0.,atol=1.e-6)
    assert (top<=[9.,2.,2.]).all()
    air=table(p,'分部气动',[0,1,2,3])
    wind=first_time(air[:,0],np.linalg.norm(air[:,1:],axis=1)>.1)
    assert wind is not None
    extra=np.linalg.norm(f[:,6:9],axis=1)
    onset=first_time(t,active&(extra>4.))
    progress_start=first_time(t,active&(f[:,-1]<=.201))
    near=active&(t>=wind)
    # Warmup 4 unavailable packets latch the decaying memory for 197 steps at t=0.
    startup=1.-.68*.995**197
    np.testing.assert_allclose(f[200,-1],startup,atol=1.e-9,rtol=0.)
    trace=np.column_stack([t,s,v,f[:,-1],extra,f[:,9],np.linalg.norm(vel,axis=1),
                           np.linalg.norm(accref,axis=1),np.linalg.norm(jerk,axis=1)])
    np.savetxt(OUT/f'{seed}原调速复算.csv',trace[active],delimiter=',',fmt='%.10g',comments='',encoding='utf-8-sig',
        header='任务秒,路线进度秒,进度速率,下一周期目标,估计附加力牛,最大名义利用率,参考速度米每秒,参考加速度米每二次方秒,参考加加速度米每三次方秒')
    return dict(风场=seed,历史轨迹约束通过=ok,末控制秒=t[-1],最终进度秒=s[-1],位置峰值米=info['最大位置误差_米'],
          绳向峰值度=stage['绳向误差峰值_度'],机距最小米=stage['最小机间距离_米'],启动目标=f[200,-1],
          首次遇风秒=wind,附加力首次超4牛秒=onset,首次目标触底秒=progress_start,遇风时速率=np.interp(wind,t,v),
          遇风后最低速率=v[near].min(),目标不高于零点二零一秒=np.count_nonzero(near&(f[:,-1]<=.201))*.01,
          末速率=v[-1],参考速度峰值=top[0],参考加速度峰值=top[1],参考加加速度峰值=top[2],
          中止原因=info['异常'] or '',控制摘要=digest(p/'未知扰动反馈.csv'),原始记录=p.relative_to(ROOT.parent).as_posix())

def run():
    import sys
    if sys.platform=='win32':
        from local_offline import install
        install()
    from mountain_mission import make_mountain_mission
    from blind_transport import Route
    import json
    task=json.loads((ROOT/'参数设置/运输任务/山地圆柱运输任务.json').read_text(encoding='utf8'))
    original,_=make_mountain_mission(task)
    path=Route(original,201.).path
    OUT.mkdir(parents=True,exist_ok=True)
    rows=[audit_one(seed,path) for seed in base.SEEDS]
    save(OUT/'原调速进度复核.csv',rows)
    return rows

if __name__=='__main__':
    print('核对完成',len(run()))
