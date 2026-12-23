"""Independent audits for power levels and measured-force lag candidate."""
import argparse
import hashlib
import numpy as np
from plan_grade import NAME,ROOT,DATA,OUT,GRADES,label,ratios,base
from plan_ten import folder
from plan_allocation_evidence import save,meta,table
from plan_allocation_report import digest,audit

NOMINAL=931.95
def frozen(seed):
    return folder('首批' if seed in (7241,7246) else '正常动力补齐',seed,'D')

def first(x):
    hits=np.flatnonzero(x)
    return int(hits[0]) if len(hits) else None

def first_time(t,mask):
    i=first(mask)
    return None if i is None else float(t[i])

def clipping(a,limits):
    return np.any(a[:,1:4]>np.array(limits)+1.e-9,axis=1)

def initial(a):
    # t=0 is the first post-step value. Confirm first step is below rate caps.
    alpha=-np.expm1(-.01/.05)
    start=(a[0,7:10]-alpha*a[0,4:7])/(1.-alpha)
    assert np.max(abs(a[0,7:10]-start))<30.
    return start

def screen():
    # Prefix proof only: all dynamics coincide until first saturation because
    # only actuator upper bounds differ. Do not extrapolate a clipped trajectory.
    rows=[]
    for seed in base.SEEDS:
        p=frozen(seed)
        cfg=meta(p,'初始参数与来源')
        job,_=base.spec(seed,'D')
        assert cfg['研究实验配置']==job.case_config
        a=table(p,'执行器请求与实际')
        assert len(a)==25301 and (a[:,1:4]==a[:,4:7]).all()
        assert np.max(a[:,1:4])<=NOMINAL*.945+1.e-8
        start=initial(a)
        assert min(start)>0. and max(start)<NOMINAL*.85
        for level,i in GRADES:
            cap=NOMINAL*np.array(ratios(level,i))
            hit=first(clipping(a,cap))
            rows.append(dict(风场=seed,档位=level,机号=i,触限=hit is not None,
                首次触限任务秒=None if hit is None else a[hit,0]-2.,
                首次触限机号=None if hit is None else '+'.join(str(j+1) for j in np.flatnonzero(a[hit,1:4]>cap+1.e-9)),
                首帧最大超限牛=None if hit is None else (a[hit,1:4]-cap).max(),
                初始推力峰值牛=start.max(),原始记录=p.relative_to(ROOT.parent).as_posix()))
    save(OUT/'十场首触限筛查.csv',rows)
    return rows

def check_actuator(a,cfg):
    spec=cfg['研究实验配置']['执行器']
    limits=np.asarray(cfg['执行器模型']['逐机可用推力上限_牛'])
    np.testing.assert_allclose(limits,NOMINAL*np.array(spec['可用推力比例']),rtol=0.,atol=1.e-9)
    moment=np.diagonal(cfg['统一基准']['机体惯量'],axis1=1,axis2=2).ravel()*spec['假设角加速度预算_弧度每二次方秒']
    np.testing.assert_allclose(a[:,0],np.arange(len(a))*.01,atol=1.e-8,rtol=0.)
    assert np.isfinite(a).all() and a.shape[1]==37
    alpha=-np.expm1(-.01/spec['时间常数_秒'])
    for s,n,low,hi,v,init in [(1,3,0.,limits,spec['推力变化率_牛每秒'],initial(a)),
                               (10,9,-moment,moment,spec['力矩变化率_牛米每秒'],np.zeros(9))]:
        request=a[:,s:s+n]
        target=a[:,s+n:s+2*n]
        actual=a[:,s+2*n:s+3*n]
        prev=np.vstack([init,actual[:-1]])
        np.testing.assert_allclose(target,np.clip(request,low,hi),atol=1.e-9,rtol=0.)
        np.testing.assert_allclose(actual,prev+np.clip(alpha*(target-prev),-.01*v,.01*v),atol=1.e-9,rtol=0.)
    return limits,moment

def paired_prefix(a,baseline,cap):
    k=first(clipping(baseline,cap))
    hits=first(clipping(a,cap))
    if hits!=k:raise ValueError('首触限与预测不一致')
    n=len(baseline) if k is None else k
    if len(a)<n:raise ValueError('触限前提前中止')
    np.testing.assert_array_equal(a[:n],baseline[:n])
    if k is not None:
        np.testing.assert_array_equal(a[k,1:4],baseline[k,1:4])
        np.testing.assert_array_equal(a[k,10:19],baseline[k,10:19])
    return n

def summarize(p,level,i,baseline):
    source=frozen(7241)
    normal=meta(source,'初始参数与来源')
    cfg=meta(p,'初始参数与来源')
    snap=meta(p.parent,'运行配置')
    assert snap['代码']==meta(source.parent,'运行配置')['代码']
    for file,key in snap['代码'].items():
        assert digest(p.parent/'试验代码'/file)==key
    if level!=100:
        assert digest(p.parent/'试验代码/plan_grade.py')==(p.parent/'分级入口摘要.txt').read_text()
        normal['研究实验配置']['执行器']['可用推力比例']=ratios(level,i)
    assert cfg['研究实验配置']==normal['研究实验配置']==snap['配置']
    for name in ('起始真实状态','随机种子','统一基准','实际通信反馈','控制周期_秒','物理积分步_秒','实际生效参数',
                 '上游源码SHA256','外部控制源码SHA256','控制增益生效值'):
        assert normal[name]==cfg[name],name
    assert normal['任务']['环境']==cfg['任务']['环境']
    a=table(p,'执行器请求与实际')
    limits,moment=check_actuator(a,cfg)
    n=paired_prefix(a,baseline,limits)
    if n==len(baseline):
        assert digest(p/'中文采样数据.csv')==digest(source/'中文采样数据.csv')
    stage=meta(p,'阶段统一验收')
    info=meta(p,'结果摘要')
    x=table(p,'中文采样数据')
    e=np.linalg.norm(x[:,1:4]-x[:,4:7],axis=1)
    guard=table(p,'廊道扰动与几何检查',[0,7])
    angles=table(p,'控制误差诊断',[0,5,15,25])
    tilt=np.degrees(np.arccos(np.clip(1.-2.*(x[:,25::18]**2+x[:,26::18]**2),-1.,1.))).max(axis=1)
    np.testing.assert_allclose([e.max(),angles[:,1:].max()],[info['最大位置误差_米'],stage['绳向误差峰值_度']])
    force=np.any(abs(a[:,1:4]-a[:,4:7])>1.e-9,axis=1)
    torque=np.any(abs(a[:,10:19]-a[:,19:28])>1.e-9,axis=1)
    ok=bool(stage['通过'] and not info['异常'] and not (force|torque).any() and tilt.max()<=30.
           and not info['松紧切换事件数'] and not guard[:,1].any() and stage['最小机间距离_米']>4.5
           and abs(x[-1,0]-251.)<1.e-6)
    fb=table(p,'未知扰动反馈',[0,23,24,25,26])
    np.testing.assert_allclose(fb[:,2:4],1.,atol=1.e-8,rtol=0.)
    np.testing.assert_allclose(fb[:,1],np.clip(fb[:,0],0.,251.),atol=1.e-6,rtol=0.)
    assert abs(a[:,1:4]).max()<=NOMINAL*.945+1.e-8
    ms=1000.*fb[:,4]
    return dict(档位=level,机号=i,轨迹约束通过=ok,末记录秒=x[-1,0],终点保持=stage['终点验收']['终点条件通过'],
        位置峰值米=e.max(),绳向峰值度=angles[:,1:].max(),机体最大倾角度=tilt.max(),机距最小米=stage['最小机间距离_米'],
        最低拉力牛=stage['最小实际拉力_牛'],松绳切换=info['松紧切换事件数'],障碍接触记录数=np.count_nonzero(guard[:,1]),
        请求余量最小牛=(limits-a[:,1:4]).min(),请求力矩最大比例=(abs(a[:,10:19])/moment).max(),
        推力裁剪周期=force.sum(),力矩裁剪周期=torque.sum(),首次裁剪秒=first_time(a[:,0]-2.,force|torque),
        首次位置超限秒=first_time(x[:,0],e>.5),首次绳向超限秒=first_time(angles[:,0],angles[:,1:].max(axis=1)>10.),
        核对一致前缀周期=n,执行器周期=len(a),并发平均毫秒=ms.mean(),并发P99毫秒=np.percentile(ms,99),并发超10毫秒次数=(ms>10.).sum(),
        失败项='、'.join(k for k,v in stage['各项'].items() if not v),中止原因=info['异常'] or '',
        原始记录=p.relative_to(ROOT.parent).as_posix(),执行摘要=digest(p/'执行器请求与实际.csv'))

def grade(batch):
    p=frozen(7241)
    a=table(p,'执行器请求与实际')
    rows=[summarize(p,100,0,a)]
    for level,i in GRADES:
        child,=(DATA/batch/label(level,i)).glob('第*')
        rows.append(summarize(child,level,i,a))
    save(OUT/'动力分级闭环.csv',rows)
    return rows

def slew_audit(p,team,progress=None):
    """Reconstruct per-line targets at 100 Hz. Never sum maxima on different cables."""
    log=table(p,'未知扰动反馈',[0,19,20,21,23])
    health=table(p,'测力闭环诊断',[0,20,21,22])
    internal=table(p,'内力优化',[*range(1,10),22])
    n=len(log)
    np.testing.assert_allclose(log[:,0],health[:,0],atol=1.e-7,rtol=0.)
    steer=health[:,1:]
    desired=team.nominal(log[:,4])
    if progress is not None:
        assert len(progress)==n
        vel=team.route.path(log[:,4],1)
        desired=desired*progress[:,1:2]**2+team.mass*vel*progress[:,2:3]
    desired-=steer*team.tracker.cfg['前馈']
    if (p/'合力缺口反馈.csv').exists():
        desired[:,:2]+=table(p,'合力缺口反馈',[6,7])[:n]
    demand=team.static+(desired@team.P.T+internal[:n,:9]).reshape(-1,3,3)
    last=team.static.copy()
    base=np.empty_like(demand)
    targets=np.empty_like(demand)
    for j,want in enumerate(demand):
        step=want-last
        length=np.sqrt((step*step).sum(axis=1))
        base[j]=last+step*np.minimum(1.,.86*team.step_limit/np.maximum(length,1.e-9))[:,None]
        axis=base[j]/np.sqrt((base[j]**2).sum(axis=1,keepdims=True))
        last=targets[j]=base[j]+axis*log[j,1:4,None]
    prev=np.concatenate([team.static[None,:,:],targets[:-1]])
    db=np.linalg.norm(base-prev,axis=2)
    np.testing.assert_allclose(db.max(axis=1)/.01,internal[:n,-1],atol=1.e-6,rtol=0.)
    assert (db+abs(log[:,1:4])).max()<=team.step_limit+1.e-8
    measured=table(p,'未知扰动反馈',[3,4,5,6,7,8])
    trim=table(p,'测力闭环诊断',[14,15,16])
    valid=measured[:,3:]==1
    np.testing.assert_allclose(np.linalg.norm(base,axis=2)[valid],(trim+measured[:,:3])[valid],atol=1.e-6,rtol=0.)
    rate=np.linalg.norm(targets-prev,axis=2).max()/.01
    assert rate<=25.000001
    if progress is not None:
        return targets,rate
    return rate

def pair(batch):
    from plan_force_balance import model_for_d
    _,team=model_for_d()
    rows=[]
    for seed in [7241,7246]:
        ref=frozen(seed)
        p,=(DATA/batch/str(seed)).glob('第*')
        assert meta(ref.parent,'运行配置')==meta(p.parent,'运行配置')
        for name,h in meta(p.parent,'附加模块摘要').items():
            assert digest(p.parent/'试验代码'/name)==h
        for path,method in ((ref,'原分配'),(p,'合力缺口反馈')):
            result,_,refpath=audit(path)
            if path==ref:
                traj=refpath
            else:
                m=min(len(traj),len(refpath))
                np.testing.assert_allclose(traj[:m],refpath[:m],atol=1.e-9,rtol=0.)
            check_actuator(table(path,'执行器请求与实际'),meta(path,'初始参数与来源'))
            bound=slew_audit(path,team)
            shift=0.
            if path==p:
                z=table(path,'合力缺口反馈')
                shift=np.linalg.norm(z[:,6:8],axis=1).max()
                assert shift>0 and not z[z[:,1]==0,4:6].any()
            result.update(方法=method,修正峰值牛=shift,目标变化率峰值牛每秒=bound)
            rows.append(result)
    save(OUT/'合力时序对照.csv',rows)
    return rows

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('part',choices=['筛查','分级','时序'])
    cli.add_argument('--batch')
    a=cli.parse_args()
    OUT.mkdir(parents=True,exist_ok=True)
    if a.part=='筛查':screen()
    if a.part=='分级':grade(a.batch or '固定分配')
    if a.part=='时序':pair(a.batch or '合力时序')
