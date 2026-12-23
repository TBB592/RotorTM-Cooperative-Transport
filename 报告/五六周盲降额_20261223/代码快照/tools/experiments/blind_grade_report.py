"""Independent week 5/6 scorecard. Full trials only. Include failures."""
import sys
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
from accept_trial import ROOT,MARGINS,digest,trial
from blind_grade_trial import OUT,DATA,PRIOR
from plan_grade_report import check_actuator,table,meta,frozen,save,first_time,slew_audit,initial
import numpy as np
import json

def score(folder,model):
    args=meta(folder,'验收设置')
    seed,budget,level,index,variant=[args[k] for k in ('风场','设计预算','物理档位','物理机号','候选')]
    job,source=trial(seed,budget,level,index,variant)
    snap=meta(folder,'运行配置')
    ref=frozen(seed)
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
    assert cfg['上游源码SHA256'] and cfg['随机种子']==seed-1141
    stage=meta(p,'阶段统一验收')
    info=meta(p,'结果摘要')
    a=table(p,'执行器请求与实际')
    cap,moment=check_actuator(a,cfg)
    b=table(ref,'执行器请求与实际')
    np.testing.assert_allclose(initial(a),initial(b),rtol=0.,atol=1.e-8)
    lower=931.95*(1.-MARGINS[budget])
    delta=cap-a[:,1:4]
    used=np.sum(abs(a[:,1:4]-lower)<1.e-6,axis=1)
    clip=np.any(abs(a[:,1:4]-a[:,4:7])>1.e-9,axis=1)
    cut=np.any(abs(a[:,10:19]-a[:,19:28])>1.e-9,axis=1)
    ratio=abs(a[:,10:19])/moment
    assert a[:,1:4].max()<=lower+1.e-8 and ratio.max()<=1.+1.e-9
    x=table(p,'中文采样数据')
    oldx=table(ref,'中文采样数据')
    np.testing.assert_allclose(x[:,[0,4,5,6,15,16,17]],oldx[:len(x),[0,4,5,6,15,16,17]],rtol=0.,atol=1.e-8)
    e=np.linalg.norm(x[:,1:4]-x[:,4:7],axis=1)
    tilt=np.degrees(np.arccos(np.clip(1.-2.*(x[:,25::18]**2+x[:,26::18]**2),-1.,1.))).max()
    d=table(p,'控制误差诊断',[0,5,15,25])
    line=d[:,1:].max(axis=1)
    guard=table(p,'廊道扰动与几何检查',[0,7])
    fb=table(p,'未知扰动反馈',[0,1,2,6,7,8,23,24,25,26])
    use=fb[:,0]>=0.
    assert (fb[use,1]<=fb[use,2]+1.e-8).all() and (fb[use,2]<=fb[use,0]+2.+1.e-8).all()
    np.testing.assert_allclose(fb[:,7:9],1.,atol=1.e-8,rtol=0.)
    np.testing.assert_allclose(fb[:,6],np.clip(fb[:,0],0.,251.),atol=1.e-6,rtol=0.)
    np.testing.assert_allclose([e.max(),line.max()],[info['最大位置误差_米'],stage['绳向误差峰值_度']])
    rate=slew_audit(p,model)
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
    profile=args.get('调度','直通')
    ids=np.arange(n)
    over=0
    if profile!='直通':
        assert gate.shape==(n,6)
        if profile=='实测回放':
            file=PRIOR/'独立计时/裕度_7246_精简.csv'
            assert digest(file)==args['计时源摘要']
            duration=np.loadtxt(file,delimiter=',',skiprows=1,usecols=1)[:n]/1000.
        else:
            assert profile in ('本机计时','加速计时')
            duration=ms[:n]/1000.
        ends=np.empty(n)
        end=0.
        for j,dt in enumerate(duration):
            end=max(j*.01,end)+dt
            ends[j]=end
        wait=ends-duration-ids*.01
        delay=np.maximum(0.,ends-(ids+1)*.01)
        missed=delay>1.e-12
        chosen=np.maximum.accumulate(np.where(missed,-1,ids))
        assert chosen.min()>=0
        np.testing.assert_allclose(gate,np.c_[ids,duration,wait,delay,missed,chosen],rtol=0.,atol=1e-9)
        over=int((duration>.01).sum())
        ids=chosen
    else:
        assert gate is None
    np.testing.assert_allclose(a[:,[1,2,3,*range(10,19)]],command[ids,2:14],atol=1e-8,rtol=0.)
    assert np.min(table(p,'预张与几何反馈')[:,3:6])>.5
    assert levelmax<=.95+1e-8 and np.all(internal[:,19]<=internal[:,18]+1e-8)
    q=table(p,'绳索几何状态',[5,11,17])
    active=None
    if variant=='前导':
        measure=table(p,'预张与几何反馈')
        assert measure.shape[1]==9 and len(measure)==len(internal)
        np.testing.assert_allclose(measure[:,6:],lower,atol=1.e-7,rtol=0.)
        assert levelmax<=.95+1.e-8 and np.all(internal[:,19]<=internal[:,18]+1.e-8)
        assert np.min(measure[:,3:6])>.5
        active=(measure[:,2]>.01).sum()*.01
    ok=bool(stage['通过'] and not info['异常'] and not (clip|cut).any() and tilt<=30.
        and not info['松紧切换事件数'] and not guard[:,1].any() and stage['最小机间距离_米']>4.5
        and abs(x[-1,0]-251.)<1.e-6 and rate<=25.000001)
    ok=ok and stage['最小实际拉力_牛']>.5 and e.max()<=.5 and line.max()<=10. and info['载荷倾角峰值_度']<=45.
    air=table(p,'分部气动',[0,1,2,3])
    return dict(调度=profile,调度输入超期数=over,保持次数=int((ids!=np.arange(n)).sum()),最长连续保持周期=int((np.arange(n)-ids).max()),风场=seed,方案=variant,预算=budget,实际档位=level,机号=index,控制上限牛=lower,轨迹约束通过=ok,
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
    from plan_force_balance import model_for_d
    _,model=model_for_d()
    rows=[]
    for f in sorted(DATA.rglob('验收设置.json')):
        r=score(f.parent,model)
        rows.append(r)
        print(r['调度'],r['风场'],r['实际档位'],r['机号'],r['轨迹约束通过'],r['位置峰值米'],r['绳向峰值度'],r['保持次数'],flush=True)
    for level in (85,90):
        selected=[r for r in rows if r['风场']==7241 and r['实际档位']==level]
        if len(selected)==3:
            assert {r['机号'] for r in selected}=={1,2,3}
            assert len({r['执行摘要'] for r in selected})==1
            assert len({digest(ROOT.parent/r['原始记录']/'中文采样数据.csv') for r in selected})==1
    if rows:save(OUT/'盲降额与超期验收.csv',rows)
    windows=[]
    for f in sorted(DATA.rglob('区间结果.json')):
        r=meta(f.parent,'区间结果')
        h=table(f.parent,'区间')
        cfg=meta(f.parent,'设置')
        assert cfg['执行器']['可用推力比例']==[.9,1.,1.]
        assert np.isclose(h[0,0],127.) and abs(h[-1,0]-r['末时刻'])<.051
        assert h[:,4].max()<=.899*931.95+1.e-7
        np.testing.assert_allclose([h[:,1].max(),h[:,2].max(),h[:,3].min()],
            [r['位置峰值米'],r['绳向峰值度'],r['最小机距米']])
        done=bool(not r['停止'] and abs(r['末时刻']-161.)<1e-6)
        ok=done and r['位置峰值米']<=.5 and r['绳向峰值度']<=10. and r['最小机距米']>4.5
        windows.append(dict(批次=f.parent.parent.name,**r,走完短段=done,短段筛查通过=ok,
            竖直误差峰值米=np.max(abs(h[:,8])),峰值时刻秒=h[h[:,1].argmax(),0],记录=f.relative_to(ROOT.parent).as_posix()))
    if windows:save(OUT/'全部开发短段.csv',windows)

if __name__=='__main__':main()
