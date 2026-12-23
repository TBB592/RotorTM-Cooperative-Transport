"""Evaluate all native development trials, keeping safety stops in the denominator."""
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from support_trial import DATA,KIND,ROOT

OUT=ROOT.parent/'报告'/KIND


def read(folder):
    def table(name,cols=None):
        return np.loadtxt(folder/(name+'.csv'),delimiter=',',skiprows=1,
                          encoding='utf-8-sig',usecols=cols,ndmin=2)
    def meta(name):
        return json.loads((folder/(name+'.json')).read_text(encoding='utf8'))
    info=meta('支撑试验')
    for name,digest in info['源码'].items():
        assert hashlib.sha256((folder/'控制源码快照'/name).read_bytes()).hexdigest()==digest
    stage=meta('阶段统一验收')
    summary=meta('结果摘要')
    s=table('中文采样数据')
    a=table('执行器请求与实际')
    b=table('竖直支撑')
    f=table('未知扰动反馈',[0,-1])
    assert np.isfinite(f).all() and np.isfinite(a).all()
    assert np.allclose(b[:,0],f[:,0]) and np.allclose(f[:,0],a[:,0]-2)
    assert np.allclose(np.diff(f[:,0]),.01) and np.allclose(a[:,1:4],b[:,4:7])
    assert np.allclose(a[:,0],.01*np.arange(len(a)))
    thrust=(np.abs(a[:,1:4]-a[:,4:7])>1.e-8).any(axis=1)
    moments=(np.abs(a[:,10:19]-a[:,19:28])>1.e-8).any(axis=1)
    timing=f[:,1]*1000
    err=np.linalg.norm(s[:,1:4]-s[:,4:7],axis=1)
    assert abs(max(err)-summary['最大位置误差_米'])<1e-8
    x=s[:,18:].reshape(-1,3,18)
    tilt=np.degrees(np.arccos(np.clip(1-2*(x[:,:,7]**2+x[:,:,8]**2),-1,1)))
    sep=np.linalg.norm(x[:,:,:3]-np.roll(x[:,:,:3],1,axis=1),axis=2).min(axis=1)
    assert np.isclose(min(sep),stage['最小机间距离_米'])
    first=np.flatnonzero(err>.5)
    ok=(stage['通过'] and not thrust.any() and not moments.any() and tilt.max()<=30.
        and not summary['松紧切换事件数'] and s[-1,0]<=300 and not (timing>10).any())
    # The simulator records the true air loads only on the evaluation side.
    # Compare a hypothetical zero CM acceleration with the blind resultant bound.
    air=table("分部气动")
    k=np.searchsorted(np.round(air[:,0],5),np.round(s[:,0],5))
    assert np.allclose(air[k,0],s[:,0])
    box=air[k,43:46]
    net=air[k,43:64].reshape(-1,7,3).sum(axis=1)
    cm_gap=3*792.1575-np.linalg.norm([0.,0.,2354.4]-net,axis=1)
    j=np.searchsorted(np.round(b[:,0],5),np.round(s[:,0],5))
    assert np.allclose(b[j,0],s[:,0])
    audit=np.column_stack((s[:,0],s[:,1:4]-s[:,4:7],err,sep,box,net,b[j,3],b[j,2],cm_gap,b[j,-2]))
    np.savetxt(OUT/(folder.parent.name+'时序.csv'),audit,delimiter=',',comments='',fmt='%.7f',
       encoding='utf-8-sig',header='秒,误差X,误差Y,误差Z,误差模,机距,箱体力X,箱体力Y,箱体力Z,全系统气动力X,全系统气动力Y,全系统气动力Z,载荷水平外力估计模,控制器竖直差额,质心零加速度必要条件余量,进度倍率')
    row=dict(试验=folder.parent.name,通过=bool(ok),原统一验收=stage['通过'],任务末记录秒=s[-1,0],
             最大误差米=max(err),位置均方根米=summary['位置RMSE_米'],
             首超半米秒=s[first[0],0] if len(first) else '',最小记录机距米=min(sep),
             最大绳向误差度=stage['绳向误差峰值_度'],最高机体倾角度=tilt.max(),
             最低张力牛=stage['最小实际拉力_牛'],最大请求牛=a[:,1:4].max(),
             最低盲预算余量牛=792.1575-a[:,1:4].max(),最低竖直支撑差额牛=b[:,2].min(),
             推力裁剪周期=thrust.sum(),力矩裁剪周期=moments.sum(),
             控制周期数=len(f),平均毫秒=timing.mean(),P99毫秒=np.percentile(timing,99),
             最长毫秒=max(timing),超10毫秒次数=(timing>10.).sum(),最低进度速率=b[:,-2].min(),
             实际指令摘要=hashlib.sha256(a.tobytes()).hexdigest(),异常=summary['异常'] or '',
             原始记录=str(folder.relative_to(ROOT.parent)))
    return row,(s[:,0],err,sep,b,timing)


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    rows=[]
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False})
    fig,axes=plt.subplots(2,2,figsize=(12,7),layout='constrained')
    for d in sorted(DATA.glob('*/第*/支撑试验.json')):
        row,(t,err,sep,b,ms)=read(d.parent)
        rows.append(row)
        print(row['试验'],row['通过'],row['最大误差米'],row['P99毫秒'],row['最长毫秒'],row['超10毫秒次数'])
        duplicate=any(row['实际指令摘要']==r['实际指令摘要'] for r in rows[:-1])
        label=row['试验'].split('_')[-1]+' 倍'
        for ax,x,y in zip(axes.flat,[t,t,b[:,0],b[:,0]],[err,sep,b[:,-2],ms]):
            if ax==axes[1,1]:
                label=row['试验'].split('_')[1]+' / '+label
                sel=np.arange(0,len(ms),100)
                x,y=x[sel],np.maximum.reduceat(y,sel)
            elif duplicate:continue
            ax.plot(x,y,label=label,lw=1.35)
    for ax,title,limit in zip(axes.flat,['载荷位置误差（米）','最小机间距（米）','在线进度速率','每秒最长控制耗时（毫秒）'],[.5,4.5,None,10]):
        ax.set(title=title,xlabel='任务时间（秒）')
        ax.grid(alpha=.2)
        if limit:ax.axhline(limit,color='#ae3e38',ls='--',lw=1)
    axes[0,0].legend()
    axes[1,1].legend(ncol=2,fontsize=8)
    fig.suptitle('单机推力上限下降 15%  |  相同指令的轮换组重合，停算后不补点',fontsize=14)
    fig.savefig(OUT/'闭环对照.png',dpi=160)
    with (OUT/'逐次审计.csv').open('w',newline='',encoding='utf-8-sig') as stream:
        w=csv.DictWriter(stream,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

if __name__=='__main__':main()
