"""Fixed-pace C/D comparison. Use archived data only, never simulator feedback."""
import argparse
import hashlib
import numpy as np
from plan_allocation_trial import DATA, ROOT, OUT, PERIOD
from plan_allocation_evidence import table, meta, align, inspect, save
from centroid_report import plt


def digest(f):
    return hashlib.sha256(f.read_bytes()).hexdigest()


def audit(p):
    snap=meta(p.parent,'运行配置')
    for name,sha in snap['代码'].items():
        assert digest(p.parent/'试验代码'/name)==sha
    assert digest(ROOT.parent/snap['参数来源'])==snap['来源摘要']
    cfg=meta(p,'初始参数与来源')
    assert cfg['研究实验配置']==snap['配置']
    seed=snap['风场种子']
    assert cfg['随机种子']==snap['测量种子']==seed-1141
    assert cfg['任务']['环境']['廊道扰动']['随机阵风']['种子']==seed
    np.testing.assert_allclose(cfg['执行器模型']['逐机可用推力上限_牛'],931.95)
    assert cfg['控制周期_秒']==.01 and cfg['物理积分步_秒']==.005
    choice=snap['分组']
    fault=snap['测力异常']
    assert (choice=='D14')==(p/'双侧动量.csv').exists()
    assert (choice!='C')==(p/'内力优化.csv').exists()
    stage=meta(p,'阶段统一验收')
    info=meta(p,'结果摘要')
    row,z=inspect(p,choice,seed,choice!='C')
    times=table(p,'未知扰动反馈',[0,1,2,6,7,8,23,24,25,26])
    np.testing.assert_allclose(times[:,7:9],1.,atol=1.e-9,rtol=0)
    np.testing.assert_allclose(times[:,6],np.clip(times[:,0],0.,PERIOD),atol=1.e-6,rtol=0.)
    use=times[:,0]>=0.
    assert (times[use,1]<=times[use,2]+1.e-7).all()
    assert (times[use,2]<=times[use,0]+2.+1.e-7).all()
    a=table(p,'执行器请求与实际')
    np.testing.assert_allclose(a[:,0],times[:,0]+2.,atol=1.e-6,rtol=0.)
    hard=(np.max(abs(a[:,1:4]-a[:,4:7]),axis=1)>1.e-8)|(np.max(abs(a[:,10:19]-a[:,19:28]),axis=1)>1.e-8)
    x=table(p,'中文采样数据')
    tilt=np.degrees(np.arccos(np.clip(1.-2.*(x[:,25::18]**2+x[:,26::18]**2),-1.,1.))).max()
    collisions=table(p,'廊道扰动与几何检查',[7]).max()
    np.testing.assert_allclose([row['位置峰值米'],row['绳向峰值度'],row['最小机距米']],
        [info['最大位置误差_米'],stage['绳向误差峰值_度'],stage['最小机间距离_米']])
    ok=bool(stage['通过'] and not info['异常'] and not hard.any() and tilt<=30.
        and not info['松紧切换事件数'] and not collisions and row['最小机距米']>4.5
        and row['末记录秒']<=300. and abs(row['末记录秒']-PERIOD)<1.e-6)
    ms=1000.*times[:,9]
    missing=(times[:,4]==0.)&use
    assert not missing.any() or fault
    count=0
    rmse=None
    filter_frames=0
    if choice=='D14':
        log=table(p,'单绳重建')
        select=log[:,2]>0.
        count=int(select.sum())
        filter_frames=int(table(p,'测力预处理',[-1]).sum())
        if count:
            assert fault and (log[select,2]==2.).all() and (log[select,7]==0.).all()
            truth=align(log[select,1],table(p,'挂点测力反馈',range(10)))
            rmse=np.sqrt(np.mean((np.linalg.norm(truth[:,4:7],axis=1)-log[select,3])**2))
    air=table(p,'分部气动',[0,1,2,3])
    wind=air[np.linalg.norm(air[:,1:],axis=1)>.1,0]
    row.update(测力中断=fault,全项通过=ok,终点通过=stage['终点验收']['终点条件通过'],
        失败项='、'.join(k for k,v in stage['各项'].items() if not v),异常=info['异常'] or '',
        进度速率最小值=times[:,7].min(),进度速率最大值=times[:,7].max(),
        位置RMSE米=np.sqrt(np.mean(z[:,1]**2)),最低拉力牛=stage['最小实际拉力_牛'],最大机体倾角度=tilt,
        碰撞峰值=collisions,松紧切换=info['松紧切换事件数'],执行周期数=len(a),
        已执行硬裁剪周期=int(hard.sum()),平均毫秒=ms.mean(),P99毫秒=np.percentile(ms,99),
        最长毫秒=ms.max(),超10毫秒数=int((ms>10.).sum()),测力无效帧=int(missing.sum()),
        重建帧数=count,重建RMSE牛=rmse,高噪滤波帧=filter_frames,首次遇风秒=wind[0] if len(wind) else None,
        状态摘要=digest(p/'中文采样数据.csv'),执行摘要=digest(p/'执行器请求与实际.csv'),
        原始记录=p.relative_to(ROOT.parent).as_posix())
    return row,z,x[:,[0,4,5,6,15,16,17]]


def compare(trials):
    pairs=[]
    for (seed,fault,mode),(row,z,ref) in trials.items():
        if mode=='C':continue
        base='D' if mode=='D14' else 'C'
        if (seed,fault,base) not in trials:continue
        old,v,r=trials[seed,fault,base]
        n=min(len(r),len(ref))
        np.testing.assert_allclose(r[:n],ref[:n],atol=1.e-8,rtol=0)
        pairs.append(dict(风场=seed,测力中断=fault,原组=base,对照组=mode,共同截止秒=ref[n-1,0],
            原组全项通过=old['全项通过'],对照组全项通过=row['全项通过'],
            原组位置峰值米=v[:n,1].max(),对照组位置峰值米=z[:n,1].max(),
            原组绳向峰值度=v[:n,2].max(),对照组绳向峰值度=z[:n,2].max(),
            原组机距最小米=v[:n,3].min(),对照组机距最小米=z[:n,3].min(),
            状态完全相同=row['状态摘要']==old['状态摘要'],请求执行完全相同=row['执行摘要']==old['执行摘要']))
    return pairs


def plot(trials,out):
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False})
    groups=sorted({(seed,fault) for seed,fault,_ in trials})
    fig,axes=plt.subplots(3,len(groups),figsize=(5*len(groups),8.5),sharex=True,squeeze=False,layout='constrained')
    for col,(seed,fault) in enumerate(groups):
        for mode,color,style in [('C','#74716d','-'),('D','#006d77','-'),('D14','#c6571b','--')]:
            if (seed,fault,mode) not in trials:continue
            row,z,_=trials[seed,fault,mode]
            for i,ax in enumerate(axes[:,col]):
                ax.plot(z[:,0],z[:,i+1],style,color=color,label=mode)
                if row['异常']:ax.scatter(z[-1,0],z[-1,i+1],marker='x',color=color)
        for ax,limit,label in zip(axes[:,col],[.5,10.,4.5],['位置误差（米）','最大绳向误差（度）','最小机距（米）']):
            ax.axhline(limit,ls=':',color='black')
            ax.set(ylabel=label,xlim=(137,164))
            if fault:ax.axvspan(143.,145.,color='#f7b650',alpha=.16)
            ax.grid(alpha=.2)
        axes[0,col].legend(ncol=3,fontsize=8)
        axes[0,col].set_title(f'{seed}  '+('第二绳测力中断' if fault else '正常测力'))
        axes[2,col].set_xlabel('任务时间（秒）')
    fig.suptitle('固定 251 秒参考的配对试验 · 局部放大，叉号表示中止末帧，阴影为故障采样区间')
    fig.savefig(out/'固定进度对照.png',dpi=155)
    plt.close(fig)


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--batch',default='首批')
    batch=cli.parse_args().batch
    if not batch.isalnum():raise ValueError(batch)
    out=OUT/batch
    out.mkdir(parents=True,exist_ok=True)
    trials={}
    for p in sorted((DATA/batch).glob('*/第*/阶段统一验收.json')):
        row,z,ref=audit(p.parent)
        key=(row['风场'],row['测力中断'],row['组别'])
        assert key not in trials
        trials[key]=row,z,ref
        print(key,row['全项通过'],row['位置峰值米'],row['异常'],flush=True)
    if not trials:raise RuntimeError('批次没有完成的试验')
    pairs=compare(trials)
    save(out/'固定进度逐次验收.csv',[v[0] for v in trials.values()])
    if pairs:save(out/'共同记录区间对照.csv',pairs)
    plot(trials,out)


if __name__=='__main__':main()
