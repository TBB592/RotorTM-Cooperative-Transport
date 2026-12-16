"""Audit only after the simulation closes. Never import in the controller."""
import csv,json,hashlib
import numpy as np
from partial_trial import ROOT,OUT,DATA,groups,spec
from reserve_report import summarize,save,read,matrix,plt
from week2_report import mixed
from run_equilibrium import OUT as E10


def audit(index):
    job=spec(index)
    name=groups[index]['名称']
    p=next((DATA/name).glob('第0001次*'))
    r,ok,_=summarize(name,p)
    config=job.case_config
    cfg=read(p,'初始参数与来源')
    ok['工况复算']=cfg['研究实验配置']==config and r['测量种子']==job.seed and r['阵风种子']==job.wind_seed
    raw,status=mixed(p,'未知扰动反馈',[9])
    entry=matrix(p,'单绳重建')
    line=matrix(p,'挂点测力反馈',range(10))
    act=matrix(p,'执行器请求与实际')
    tag=entry[:,2].astype(int)
    mask=tag>0
    count=len(raw)
    t=raw[:,0]+2
    lag=round(config['标量测力']['时延_秒']*100)
    src=(np.arange(count)-lag)*.01
    observed=src>=0
    healthy=np.ones((count,3),bool)
    healthy[~observed]=False
    for i,start,end in config['标量测力']['失效区间']:
        healthy[(src>=start)&(src<end),i-1]=False
    ok['时延同步']=np.allclose(entry[:,0],t) and np.allclose(raw[observed,1],src[observed]) and np.allclose(entry[observed,1],src[observed]) and np.allclose(raw[observed,2],t[observed])
    ok['失效标志']=np.array_equal(raw[:,6:9],healthy) and np.array_equal(entry[:,6:9],healthy)
    ok['测量未伪造']=np.all(raw[:,3:6][~healthy]==0.)
    ok['仅单失效']=np.all(healthy[mask].sum(1)==2) and not np.any(healthy[mask,tag[mask]-1])
    ok['辅助窗口单列']=np.array_equal(status[:,0]=='角冲量辅助',entry[:,5].astype(bool))
    ok['估计边界']=np.all((entry[mask,3]>10.)&(entry[mask,3]<1000.)&(entry[mask,4]<=12.))
    truth=np.linalg.norm(line[:,1:].reshape(-1,3,3),axis=2)
    ix=np.rint(src[mask]*100).astype(int)
    measured=truth[ix,tag[mask]-1]
    difference=entry[mask,3]-measured
    T=raw[:,3:6].copy()
    T[mask,tag[mask]-1]=entry[mask,3]
    a=matrix(p,'余量与张力分配')
    active=entry[:,5]>0
    ok['辅助时张力保护']=np.all((T+a[:count,9:12])[active]>=.5*(T[active]+.5)-1.e-7)
    ok['预留复算']=np.max(act[:,1:4])<=931.95*.945+1.e-8
    ok['复核不符项']='、'.join(k for k,v in ok.items() if k not in ('复核通过','复核不符项','工况') and not v)
    ok['复核通过']=not ok['复核不符项']
    r.update(名称=name,组别='单绳容错',复核通过=ok['复核通过'],通过=bool(ok['复核通过'] and r['通过']),
             重建周期数=int(mask.sum()),辅助窗口周期数=int(active.sum()),异常采样数=int((observed&~healthy.all(1)).sum()),
             重建RMSE_牛=float(np.mean(difference**2)**.5) if mask.any() else None,
             重建最大绝对误差_牛=float(np.max(abs(difference))) if mask.any() else None)
    print(name,r['通过'],r['位置峰值_米'],r['重建周期数'],r['重建RMSE_牛'],ok['复核不符项'],r['失败项'],flush=True)
    return r,ok


def plot(rows):
    with (E10/'全部试验.csv').open(encoding='utf-8-sig') as f:
        ref={r['名称']:r for r in csv.DictReader(f) if r['组别']=='单项扰动' or (r['组别']=='开发验证' and r['名称']=='开发0')}
    def trajectory(r):
        path=ROOT.parent/r['原始记录']
        return path if (path/'中文采样数据.csv').exists() else OUT/'历史对照'/r['名称']
    x=matrix(trajectory(ref['开发0']),'中文采样数据',range(7))
    y=matrix(trajectory(rows[3]),'中文采样数据',range(7))
    if x.shape!=y.shape or not np.allclose(x,y,atol=1.e-6,rtol=0.):
        raise ValueError('无故障基准偏离 E10，请核对环境及日志')
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','Noto Sans CJK SC','DejaVu Sans'],
                         'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False})
    fig,axs=plt.subplots(3,1,figsize=(10,8),layout='constrained')
    for r,label,color in [(ref['二绳失效'],'E10　退出补偿','#9e503e'),(rows[1],'E11　角冲量辅助','#087873')]:
        path=trajectory(r)
        x=matrix(path,'中文采样数据')
        pos=x[:,[18,19,20,36,37,38,54,55,56]].reshape(-1,3,3)
        gap=np.linalg.norm(pos-np.roll(pos,1,axis=1),axis=2).min(1)
        for ax,y in zip(axs[:2],[np.linalg.norm(x[:,1:4]-x[:,4:7],axis=1),gap]):
            ax.plot(x[:,0],y,label=label,color=color)
            ax.set_xlim(123.,137.)
    for ax,y in zip(axs[:2],[.5,4.5]):
        ax.axhline(y,ls='--',lw=1,color='#465e6d')
        ax.axvspan(125.04,127.04,alpha=.1,color='#cb9220')
    entry=matrix(path,'单绳重建')
    line=matrix(path,'挂点测力反馈',range(10))
    m=entry[:,2]==2
    ix=np.rint(entry[m,1]*100).astype(int)
    axs[2].plot(line[:,0]-2,np.linalg.norm(line[:,4:7],axis=1),lw=2.4,color='#555d71',label='仿真真值，仅离线核对')
    axs[2].plot(entry[m,1]-2,entry[m,3],color='#087873',lw=1.2,label='第 2 绳重建值')
    axs[2].set_xlim(124.95,127.05)
    axs[2].set_xlabel('采样任务时间（秒）')
    axs[0].legend(loc='upper left',ncol=2)
    axs[2].legend(ncol=2)
    axs[1].set_xlabel('控制任务时间（秒）')
    for ax,y in zip(axs,['位置误差（米）','最小机距（米）','第 2 绳拉力（牛）']):
        ax.set_ylabel(y)
        ax.grid(alpha=.12)
    fig.suptitle('同一风廊下第 2 绳测力失效　|　上两图阴影为缺测接收区间，下图放大采样区间',fontsize=13)
    fig.savefig(OUT/'失效对照.png',dpi=150)
    plt.close(fig)


if __name__=='__main__':
    for k,d in json.loads((OUT/'冻结.json').read_text(encoding='utf8')).items():
        assert hashlib.sha256((ROOT/k).read_bytes()).hexdigest()==d,k
    rows,checks=zip(*(audit(i) for i in range(len(groups))))
    save(OUT/'容错验收.csv',rows)
    save(OUT/'日志复算.csv',checks)
    assert all(q['复核通过'] for q in checks)
    plot(rows)
