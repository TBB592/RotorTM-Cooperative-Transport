"""E18/E19 post-flight audit. No truth is passed to any controller."""
import csv
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
import numpy as np
from centroid_trial import DATA, KIND, ROOT
from horizon_trial import DATA as LEGACY

OUT=ROOT.parent/'报告'/KIND


def rms(a):
    return np.sqrt(np.mean(np.sum(a*a,axis=-1)))


def locate(src,dst):
    ix=np.searchsorted(np.round(src,6),np.round(dst,6))
    np.testing.assert_allclose(src[ix],dst,atol=1.e-7,rtol=0)
    return ix


def save(name,rows):
    with (OUT/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def check(p):
    def meta(n):
        return json.loads((p/(n+'.json')).read_text(encoding='utf-8-sig'))
    def tab(n,cols=None):
        return np.loadtxt(p/(n+'.csv'),skiprows=1,delimiter=',',usecols=cols,ndmin=2,encoding='utf-8-sig')
    info=meta('支撑试验')
    cfg=meta('初始参数与来源')
    summary=meta('结果摘要')
    stage=meta('阶段统一验收')
    seed=cfg['任务']['环境']['廊道扰动']['随机阵风']['种子']
    version=cfg['研究实验配置']['未知扰动控制']['版本']
    assert seed in (7241,7246,7242,7247) and cfg['随机种子']==seed-1141
    assert seed==info.get('风场种子',7241) and version==info.get('版本',17)
    for name,digest in info['源码'].items():
        assert hashlib.sha256((p/'控制源码快照'/name).read_bytes()).hexdigest()==digest
    assert info['参数']==cfg['研究实验配置']['未知扰动控制']['配置']
    assert cfg['物理积分步_秒']==.005 and cfg['控制周期_秒']==.01
    caps=np.full(3,931.95)
    caps[info['衰减机号']-1]*=.85
    np.testing.assert_allclose(caps,cfg['执行器模型']['逐机可用推力上限_牛'],rtol=0.,atol=1.e-8)
    assert cfg['研究实验配置']['全系统气动']['风廊风速倍率']==info['倍率']
    s=tab('中文采样数据')
    t=s[:,0]
    x=s[:,1:4]-s[:,4:7]
    err=np.linalg.norm(x,axis=1)
    assert np.isclose(err.max(),summary['最大位置误差_米'])
    u=s[:,18:].reshape(-1,3,18)
    sep=np.linalg.norm(u[:,:,:3]-np.roll(u[:,:,:3],1,axis=1),axis=2).min(axis=1)
    assert np.isclose(min(sep),stage['最小机间距离_米'])
    lean=np.degrees(np.arccos(np.clip(1-2*(u[:,:,7]**2+u[:,:,8]**2),-1.,1.)))
    h=tab('水平预测与绳力')
    r=tab('未知扰动反馈',[0,22,23,24,-1])
    a=tab('执行器请求与实际')
    b=tab('竖直支撑')
    f=tab('挂点测力反馈',range(10))
    assert np.isfinite(h).all() and np.isfinite(r).all() and np.isfinite(a).all()
    np.testing.assert_allclose(h[:,0],r[:,0])
    np.testing.assert_allclose(b[:,0],r[:,0])
    np.testing.assert_allclose(f[:,0],r[:,0]+2.,atol=1.e-7)
    np.testing.assert_allclose(r[:,0],np.arange(len(r))*.01-2.,atol=1.e-7)
    # Preserve a rejected request separately, never pad the actuator log.
    rejected=len(b)-len(a)
    assert rejected==0 or (rejected==1 and summary['异常'] and r[-1,1]>1.)
    np.testing.assert_allclose(a[:,0],r[:len(a),0]+2.,atol=1.e-7)
    np.testing.assert_allclose(a[:,1:4],b[:len(a),4:7],atol=1.e-7)
    assert b[:,4:7].min()>0 and b[:,4:7].max()<=792.10000001
    clipped=np.sum((np.abs(a[:,1:4]-a[:,4:7])>1.e-8).any(axis=1))
    torque=np.sum((np.abs(a[:,10:19]-a[:,19:28])>1.e-8).any(axis=1))
    ms=r[:,-1]*1000
    ix=locate(h[:,0],t)
    g=tab('绳索几何状态')
    np.testing.assert_allclose(t,g[:,0])
    q=g[:,1:].reshape(-1,3,6)[:,:,:3]
    goal=h[ix,10:19].reshape(-1,3,3)
    angles=np.degrees(np.arccos(np.clip((q*goal).sum(axis=2)/np.linalg.norm(goal,axis=2),-1.,1.))).max(axis=1)
    assert np.isclose(angles.max(),stage['绳向误差峰值_度'])
    air=tab('分部气动')
    aero=air[locate(air[:,0],t),43:64].reshape(-1,7,3)
    external=aero[:,0]+.5*aero[:,4:].sum(axis=1)
    load=f[ix,1:].reshape(-1,3,3)
    actual=load.sum(axis=1)
    tracking=(load-goal).sum(axis=1)
    needed=45.*np.gradient(s[:,15:18],t,axis=0)-external+[0.,0.,441.45]
    residual=actual-needed
    pressure=(b[ix,4:7].min(axis=1)>792.09999)
    level=np.zeros(len(r))
    radius=np.zeros(len(r))
    if version>=18:
        m=tab('冲量与支撑分配')
        assert m.shape==(len(h),21) and np.isfinite(m).all()
        np.testing.assert_allclose(m[:,0],h[:,0])
        level=m[:,1]
        radius=m[:,10]
        assert np.max(np.linalg.norm(m[:,8:10],axis=1))<=90.00001
        assert np.min(level)>=0. and np.max(level)<=1.
    near=(t>=135.)&(t<=170.)
    assert near.any()
    finish=stage['终点验收']
    passed=bool(stage['通过'] and not rejected and not torque and not clipped and
                not summary['松紧切换事件数'] and t[-1]<=300. and not (ms>10).any()
                and lean.max()<=30. and sep.min()>4.5 and finish['原生几何事件数']==0)
    name='E'+str(version)
    if info['模式']!='joint':name+='-'+info['模式']
    if info['倍率']==0.:name+='静风'
    j=err.argmax()
    row=dict(方案=name,风场种子=seed,降额机号=info['衰减机号'],倍率=info['倍率'],验收=passed,
          终点通过=finish['终点条件通过'],末记录秒=t[-1],最大误差米=err.max(),位置RMSE米=rms(x),
          首次超差秒=t[np.argmax(err>.5)] if np.any(err>.5) else '',最大误差时刻秒=t[j],
          峰值X米=x[j,0],峰值Y米=x[j,1],峰值Z米=x[j,2],高度绝对峰值米=max(abs(x[:,2])),
          绳向峰值度=max(angles),机距最小米=sep.min(),机身最大倾角度=lean.max(),
          最低张力牛=stage['最小实际拉力_牛'],松紧切换=summary['松紧切换事件数'],
          几何事件=finish['原生几何事件数'],最大推力请求牛=b[:,4:7].max(),
          弱机最低余量牛=np.min(caps-a[:,1:4]),最大名义预算比=r[:,1].max(),
          执行前拒绝条数=rejected,控制记录数=len(r),执行周期数=len(a),推力硬裁剪=clipped,力矩硬裁剪=torque,
          平均毫秒=ms.mean(),P99毫秒=np.percentile(ms,99),最长毫秒=ms.max(),超时数=np.sum(ms>10),
          同时顶预算秒=np.sum(a[:,1:4].min(axis=1)>792.09999)*.01,
          额外扰动全程最大权重=level.max(),软投影激活秒=(radius>1.e-6).sum()*.01,
          局部结束秒=t[near][-1],局部合力跟踪RMSE牛=rms(tracking[near,:2]),局部相对需求RMSE牛=rms(residual[near,:2]),
          中止原因=summary['异常'] or '',原始记录=str(p.relative_to(ROOT.parent)))
    calc=[0.]*5
    if version==19:
        y=tab('质心与相对几何')
        assert y.shape==(len(r),23) and np.isfinite(y).all()
        np.testing.assert_allclose(y[:,0],r[:,0])
        mask=y[:,1]>0.
        assert np.all((y[:,20]>=0.)&(y[:,20]<=1.))
        assert np.all((y[:,22]>=0.)&(y[:,22]<=1.))
        if mask.any():
            influence=np.linalg.norm(y[mask,18:20]-m[mask,8:10],axis=1)
            calc=[.01*mask.sum(),.01*np.sum(mask&(y[:,20]>.5)),y[mask,22].mean(),
                  influence.mean(),influence.max()]
    row.update(预测启用秒=calc[0],高风险秒=calc[1],平均混合系数=calc[2],共同水平力修正均值牛=calc[3],共同水平力修正峰值牛=calc[4])
    after=m[:,15:21].reshape(-1,3,2).mean(axis=1)
    post=np.linalg.norm(after,axis=1)
    row.update(限速前平均水平指令峰值牛=np.linalg.norm(m[:,8:10],axis=1).max(),
               限速后平均水平指令峰值牛=post.max(),限速后超90牛周期数=int(sum(post>90.000001)))
    z=np.c_[t,r[ix,2],x,err,angles,sep,tracking[:,:2],residual,external[:,:2],h[ix,3:5],
            pressure,level[ix],radius[ix],r[ix,3]]
    np.savetxt(OUT/(name+'_'+str(seed)+'时序.csv'),z,delimiter=',',fmt='%.7f',encoding='utf-8-sig',
             comments='',header='秒,路线进度秒,误差X米,误差Y米,误差Z米,位置误差米,绳向误差度,机距米,合力跟踪差X牛,合力跟踪差Y牛,相对需求差X牛,相对需求差Y牛,相对需求差Z牛,外力X牛,外力Y牛,补偿X牛,补偿Y牛,同时顶预算,额外扰动权重,投影量牛,参考速率')
    return row,z


def compare(results):
    paired=[]
    for seed in (7241,7246,7242,7247):
        runs=[(r,z) for r,z in results if r['风场种子']==seed and r['倍率']==1.]
        if len(runs)<2:continue
        end=min(z[-1,1] for _,z in runs)
        for r,z in runs:
            # Crop each trace at the same reference progress, keep true sample peaks.
            a=z[z[:,1]<=end+1.e-7]
            b=a[a[:,1]>=110.]
            if not len(b):continue
            paired.append(dict(风场=seed,方案=r['方案'],共同进度终点秒=end,对应任务秒=a[-1,0],
                位置峰值米=a[:,5].max(),绳向峰值度=a[:,6].max(),高度峰值米=max(abs(a[:,4])),
                局部合力跟踪RMSE牛=rms(b[:,8:10]),局部相对需求RMSE牛=rms(b[:,10:12]),
                局部补偿残差RMSE牛=rms(b[:,13:15]-b[:,15:17])))
    if paired:save('相同进度范围.csv',paired)


def folders(prefix=''):
    """Use E18 snapshots where present, never silently substitute an unpaired seed."""
    previous=[next(LEGACY.glob(f'联合joint_{seed}_单机{slot}_风速1/第*/支撑试验.json')).parent
              for seed,slot in ((7241,1),(7242,2),(7247,3))]
    previous.append(next(LEGACY.glob('静风joint_7241_单机1_风速0/第*/支撑试验.json')).parent)
    runs=[p.parent for p in sorted(DATA.glob('*/第*/支撑试验.json')) if any(
          p.parent.parent.name.startswith(prefix+tag) for tag in ('联合','静风','原版','消融'))]
    return previous+runs


def plot(results):
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False})
    fig,axes=plt.subplots(2,4,figsize=(16,7.5),layout='constrained')
    for col,(seed,slot) in enumerate(((7241,1),(7246,1),(7242,2),(7247,3))):
        for r,z in results:
            if r['风场种子']!=seed or r['方案'] not in ('E18','E19'):continue
            color='#ad5627' if r['方案']=='E18' else '#036c82'
            for ax,index in zip(axes[:,col],(5,6)):
                ax.plot(z[:,0],z[:,index],label=r['方案'],color=color,lw=1.65)
                if r['执行前拒绝条数']:
                    ax.scatter(z[-1,0],z[-1,index],s=55,marker='x',color=color,label='停机')
        axes[0,col].set_title(f'开发风场 {seed} · {slot} 号机降额')
        for ax,limit,label in zip(axes[:,col],(.5,10.),('位置误差（米）','绳向误差（度）')):
            ax.set_xlim(135.,170.)
            ax.axhline(limit,ls='--',color='firebrick',lw=1.,label='验收门槛')
            ax.set(xlabel='任务时间（秒）',ylabel=label)
            ax.legend(loc='upper right',fontsize=8,ncol=2)
            ax.grid(alpha=.2)
    for row in axes:
        top=max(ax.get_ylim()[1] for ax in row)
        for ax in row:ax.set_ylim(0.,1.2*top)
    fig.suptitle('普通风廊原生对照 · 15% 单机降额 · 135–170 秒局部放大')
    fig.savefig(OUT/'四风场原生对照.png',dpi=155)
    plt.close(fig)


def main():
    import argparse
    args=argparse.ArgumentParser()
    args.add_argument('--prefix',default='')
    prefix=args.parse_args().prefix
    if prefix and not prefix.isalnum():raise ValueError('批次前缀非法')
    global OUT
    if prefix:OUT=OUT/('复核'+prefix)
    OUT.mkdir(exist_ok=True,parents=True)
    results=[]
    for p in folders(prefix):
        r,z=check(p)
        print(r['方案'],r['风场种子'],r['末记录秒'],r['最大误差米'],r['绳向峰值度'],r['超时数'],r['验收'],flush=True)
        results.append((r,z))
    save('逐次验收.csv',[r for r,z in results])
    compare(results)
    if len(results)>=12:plot(results)


if __name__=='__main__':main()
