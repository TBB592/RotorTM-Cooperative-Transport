"""Independent week 7 scorecard. Full trials only. Include failures."""
import sys
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
from accept_trial import ROOT,MARGINS,digest
from week7_trial import OUT,DATA,PRIOR,trial
from week7_check import audit_progress
from plan_grade_report import check_actuator,table,meta,frozen,save,first_time,slew_audit,initial
import numpy as np
import json

def score(folder,model):
    args=meta(folder,'验收设置')
    seed,budget,level,index,variant=[args[k] for k in ('风场','设计预算','物理档位','物理机号','候选')]
    job,source=trial(seed,budget,level,index,variant)
    snap=meta(folder,'运行配置')
    ref,=(DATA.parent/PRIOR.name/'裕度'/f'{seed}_原预留_100_0').glob('第*')
    old=meta(ref,'初始参数与来源')
    normal=meta(ref.parent,'运行配置')
    assert snap['代码']==normal['代码']
    for name,key in {**snap['代码'],**args['附加代码']}.items():
        assert digest(folder/'试验代码'/name)==key
    assert digest(source)==snap['来源摘要']
    p,=folder.glob('第*')
    cfg=meta(p,'初始参数与来源')
    assert cfg['研究实验配置']==job.case_config==snap['配置']
    for k in ('起始真实状态','上游源码SHA256','实际通信反馈','物理积分步_秒','控制周期_秒',
              '随机种子','实际生效参数','控制增益生效值','统一基准','外部控制源码SHA256'):
        assert cfg[k]==old[k],k
    assert cfg['任务']['环境']==old['任务']['环境']
    base=old['研究实验配置']
    b=cfg['研究实验配置']['未知扰动控制']['在线进度']
    base['未知扰动控制']['在线进度']=b
    assert base==cfg['研究实验配置']
    assert cfg['上游源码SHA256'] and cfg['随机种子']==seed-1141
    stage=meta(p,'阶段统一验收')
    info=meta(p,'结果摘要')
    a=table(p,'执行器请求与实际')
    cap,moment=check_actuator(a,cfg)
    prior_log=table(ref,'执行器请求与实际')
    np.testing.assert_allclose(initial(a),initial(prior_log),rtol=0.,atol=1.e-8)
    lower=931.95*(1.-MARGINS[budget])
    delta=cap-a[:,1:4]
    used=np.sum(abs(a[:,1:4]-lower)<1.e-6,axis=1)
    clip=np.any(abs(a[:,1:4]-a[:,4:7])>1.e-9,axis=1)
    cut=np.any(abs(a[:,10:19]-a[:,19:28])>1.e-9,axis=1)
    ratio=abs(a[:,10:19])/moment
    assert a[:,1:4].max()<=lower+1.e-8 and ratio.max()<=1.+1.e-9
    x=table(p,'中文采样数据')


    e=np.linalg.norm(x[:,1:4]-x[:,4:7],axis=1)
    tilt=np.degrees(np.arccos(np.clip(1.-2.*(x[:,25::18]**2+x[:,26::18]**2),-1.,1.))).max()
    d=table(p,'控制误差诊断',[0,5,15,25])
    line=d[:,1:].max(axis=1)
    guard=table(p,'廊道扰动与几何检查',[0,7])
    fb=table(p,'未知扰动反馈',[0,1,2,6,7,8,23,24,25,26])
    use=fb[:,0]>=0.
    assert (fb[use,1]<=fb[use,2]+1.e-8).all() and (fb[use,2]<=fb[use,0]+2.+1.e-8).all()


    np.testing.assert_allclose([e.max(),line.max()],[info['最大位置误差_米'],stage['绳向误差峰值_度']])

    ms=1000.*fb[:,9]
    internal=table(p,'内力优化')
    residual=np.max(abs(internal[:,10:16]))
    assert residual<1.e-7
    levelmax=np.max(internal[:,19])
    request=table(p,'推力余量优化')
    assert digest(folder/'反馈与请求.npz')==args['输入输出摘要']
    with np.load(folder/'反馈与请求.npz') as z:
        command=z['command'][:len(a)]
        sensor=z['sensor'][:len(a)]
        gate=z['gate'] if 'gate' in z else None
    n=len(a)
    assert len(command)==len(sensor)==n
    np.testing.assert_allclose(command[:,0],a[:,0]-2,atol=1e-8,rtol=0.)
    np.testing.assert_allclose(sensor[:,0],a[:,0],atol=1e-8,rtol=0.)
    assert np.all(sensor[:,1]<=sensor[:,0]+1e-9)
    np.testing.assert_allclose(sensor[4:,54:56],sensor[4:,[1,0]],atol=1e-8,rtol=0.)
    assert np.isfinite(command).all()
    assert np.min(command[:,2:5])>=0 and np.max(command[:,2:5])<=lower+1e-8
    assert np.max(abs(command[:,5:14])/moment)<=1+1e-9
    np.testing.assert_allclose(request[:n,4:7],command[:,2:5],atol=1e-7,rtol=0.)
    audit=table(p,'联合分配')
    np.testing.assert_allclose(audit[:n,10:13],command[:,2:5],atol=1e-7,rtol=0.)
    np.testing.assert_allclose(audit[:,13:],lower,atol=1e-7,rtol=0.)
    progress,peaks=audit_progress(p,model.route,b,x,fb,command,sensor,moment)
    targets,rate=slew_audit(p,model,progress[:,1:4])
    np.testing.assert_allclose(command[:,14:],targets.reshape(len(targets),9),rtol=0.,atol=1.e-6)
    np.testing.assert_allclose(a[:,[1,2,3,*range(10,19)]],command[:,2:14],atol=1.e-8,rtol=0.)
    assert np.min(table(p,'预张与几何反馈')[:,3:6])>.5
    assert levelmax<=.95+1e-8 and np.all(internal[:,19]<=internal[:,18]+1e-8)
    q=table(p,'绳索几何状态',[5,11,17])
    active=(table(p,'预张与几何反馈')[:,2]>.01).sum()*.01
    reached=(progress[-1,1]>=251.-1e-8 and x[-1,0]<=300.+1.e-8)
    budget_time=(used>0).sum()*.01
    ok=bool(stage['通过'] and not info['异常'] and not (clip|cut).any() and tilt<=30.
        and not info['松紧切换事件数'] and not guard[:,1].any() and stage['最小机间距离_米']>4.5
        and reached and rate<=25.000001)
    ok=ok and stage['最小实际拉力_牛']>.5 and e.max()<=.5 and line.max()<=10. and info['载荷倾角峰值_度']<=45.
    air=table(p,'分部气动',[0,1,2,3])
    return dict(最低速率=progress[:,2].min(),终止速率=progress[-1,2],终止进度秒=progress[-1,1],进度完成=bool(reached),
        首次低于百分之九十九秒=first_time(progress[:,0],progress[:,2]<.99),
        低于百分之九十九累计秒=.01*sum(progress[:,2]<.99),参考速度峰值=peaks[0],参考加速度峰值=peaks[1],参考加加速度峰值=peaks[2],
        推力请求占用预算秒=budget_time,控制段最长毫秒=ms.max(),风场=seed,方案=variant,预算=budget,实际档位=level,机号=index,控制上限牛=lower,轨迹约束通过=ok,
        终点保持=stage['终点验收']['终点条件通过'],末记录秒=x[-1,0],位置峰值米=e.max(),垂直峰值米=abs(x[:,3]-x[:,6]).max(),
        位置均方根米=np.sqrt((e**2).mean()),绳向峰值度=line.max(),最小机距米=stage['最小机间距离_米'],
        最低拉力牛=stage['最小实际拉力_牛'],松紧切换=info['松紧切换事件数'],几何保护记录数=np.count_nonzero(guard[:,1]),
        机体最大倾角度=tilt,载荷最大倾角度=info['载荷倾角峰值_度'],三绳目标变化率峰值牛每秒=rate,
        预张比例峰值=levelmax,名义内力残差上界=residual,几何反馈累计秒=active,实际偏离铅垂峰值度=q.max(),
        推力峰值牛=a[:,1:4].max(),最小实际请求余量牛=delta.min(),最大力矩比例=ratio.max(),
        推力裁剪周期=clip.sum(),力矩裁剪周期=cut.sum(),控制预算三机同时用满秒=(used==3).sum()*.01,
        首次触控制预算秒=first_time(a[:,0]-2.,used>0),首次位置超限秒=first_time(x[:,0],e>.5),
        首次绳向超限秒=first_time(d[:,0],line>10.),首次遇风秒=first_time(air[:,0],np.linalg.norm(air[:,1:],axis=1)>.1),
        并发平均毫秒=ms.mean(),并发P99毫秒=np.percentile(ms,99),并发超10毫秒次数=(ms>10.).sum(),
        失败项='、'.join(k for k,val in stage['各项'].items() if not val),中止原因=info['异常'] or '',
        原始记录=p.relative_to(ROOT.parent).as_posix(),执行摘要=digest(p/'执行器请求与实际.csv'))



def main():
    import csv
    from plan_force_balance import model_for_d
    _,team=model_for_d()
    with (PRIOR/'原生验收.csv').open(encoding='utf-8-sig') as f:
        old={int(r['风场']):r for r in csv.DictReader(f) if r['实际档位']=='100'}
    rows=[]
    pairs=[]
    for path in sorted(DATA.rglob('验收设置.json')):
        row=score(path.parent,team)
        rows.append(row)
        key=row['风场']
        base=old[key]
        print(key,row['轨迹约束通过'],row['位置峰值米'],row['绳向峰值度'],row['末记录秒'],flush=True)
        pair={'风场':key,'E通过':row['轨迹约束通过'],'E完成':row['进度完成'],
              '完成时增时秒':row['末记录秒']-251. if row['进度完成'] else None}
        for name in ('位置峰值米','位置均方根米','绳向峰值度','最小机距米','推力请求占用预算秒','最小实际请求余量牛'):
            pair['D'+name]=float(base[name])
            pair['E'+name]=row[name]
        pairs.append(pair)
    if rows:
        save(OUT/'在线调速验收.csv',rows)
        save(OUT/'固定与调速对照.csv',pairs)
if __name__=='__main__':main()
