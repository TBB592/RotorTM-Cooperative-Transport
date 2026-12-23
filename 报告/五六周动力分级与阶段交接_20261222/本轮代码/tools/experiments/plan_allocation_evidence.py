"""Post-flight only. Transfer E19 accounting to E10 logs without changing the policy."""
import csv
import json
from pathlib import Path
import numpy as np
from plan_allocation_trial import ROOT, OUT
from centroid_decomposition import read as displacement
from centroid_tracking import split

norm=np.linalg.norm


def save(path,rows):
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)


def table(p,name,cols=None):
    return np.loadtxt(p/(name+'.csv'),skiprows=1,delimiter=',',usecols=cols,ndmin=2,
                      encoding='utf-8-sig')


def meta(p,name):
    return json.loads((p/(name+'.json')).read_text(encoding='utf-8-sig'))


def align(t,a):
    i=np.searchsorted(a[:,0].round(7),t.round(7))
    np.testing.assert_allclose(a[i,0],t,rtol=0.,atol=1.e-7)
    return a[i]


def targets(q,diagnostic,obs,feedback):
    """D/E only. trim = |base| - scalar reading. delta is along base direction.
    Faded trim during a dropout is not invertible, so invalid triples stay missing.
    The original diagnostic stores aircraft-to-box directions (opposite sign).
    """
    valid=(obs[:,4:7]==1.).all(axis=1)
    mag=obs[:,1:4]+feedback[:,1:4]+obs[:,7:10]
    goal=-diagnostic[:,4:34].reshape(-1,3,10)[:,:,7:10]*mag[:,:,None]
    goal[~valid]=np.nan
    assert (mag[valid]>.5).all()
    projected=q*np.sum(q*goal,axis=2,keepdims=True)
    check=norm((projected-goal).sum(axis=1),axis=1)
    np.testing.assert_allclose(check[valid],diagnostic[valid,34],atol=2.e-5,rtol=1.e-6)
    return valid,goal


def inspect(p,tag,seed,has_allocator=True):
    t,e,cm,arm,line=displacement(p)
    err=norm(e,axis=1)
    diag=align(t,table(p,'控制误差诊断'))
    angle=diag[:,[5,15,25]].max(axis=1)
    gap=align(t,table(p,'无人机间距数据'))[:,1:4].min(axis=1)
    force=align(t+2.,table(p,'挂点测力反馈',range(10)))[:,1:].reshape(-1,3,3)
    q=align(t,table(p,'绳索几何状态'))[:,1:].reshape(-1,3,6)[:,:,:3]
    a=table(p,'执行器请求与实际',range(10))
    reserve=931.95-align(t+2.,a)[:,1:4].max(axis=1)
    # Same units and time grid for every group. Never infer a C scalar target from trim.
    scalar=np.full(len(t),np.nan)
    angular=scalar.copy()
    if has_allocator:
        obs=align(t,table(p,'未知扰动反馈',[0,3,4,5,6,7,8,19,20,21]))
        trim=align(t,table(p,'测力闭环诊断',[0,14,15,16]))
        good,goal=targets(q,diag,obs,trim)
        _,mag,direction=split(force[good],goal[good])
        scalar[good]=np.sqrt(mag.mean(axis=1))
        angular[good]=np.sqrt(direction.mean(axis=1))
    def first(mask):
        return float(t[mask][0]) if mask.any() else None
    fail=err>.5
    j=np.argmax(fail) if fail.any() else np.argmax(err)
    start=max(0,j-40)
    sl=slice(start,j+1)
    n=e[j]/max(err[j],1.e-10)
    def change(v):return (v[j]-v[start])@n
    def rms(x):
        return np.sqrt(np.nanmean(x[sl]**2)) if np.isfinite(x[sl]).any() else None
    row=dict(组别=tag,风场=seed,末记录秒=t[-1],位置峰值米=err.max(),绳向峰值度=angle.max(),
             最小机距米=gap.min(),首次位置超限秒=first(fail),首次绳向超限秒=first(angle>10.),
             首次机距小于5点5米秒=first(gap<5.5),最小请求余量牛=931.95-a[:,1:4].max(),
             窗口终点='首次位置超限' if fail.any() else '位置峰值',起点秒=t[start],终点秒=t[j],
             窗内误差增量米=change(e),质心贡献米=change(cm),吊点贡献米=change(arm),
             绳投影贡献米=change(line),窗内机距变化米=gap[j]-gap[start],
             窗内标量RMSE牛=rms(scalar),窗内方向等效RMSE牛=rms(angular),
             窗内可核验帧=int(np.isfinite(scalar[sl]).sum()),窗内总帧=j-start+1,
             窗内最小请求余量牛=reserve[sl].min())
    return row,np.c_[t,err,angle,gap,scalar,angular,reserve]


def rolling_peak(t,series,cutoff):
    # Uniform grid of 41 end-inclusive samples. No event alignment or look-ahead.
    assert np.allclose(np.diff(t),.05)
    y=series[t<=cutoff+1.e-8]
    if len(y)<41:return None
    if not np.isfinite(y).all():raise ValueError("仅对三绳有效的 E10 完整测力记录计算")
    return float(np.sqrt(np.convolve(y*y,np.ones(41)/41.,mode="valid").max()))


def historical():
    OUT.mkdir(exist_ok=True,parents=True)
    file=ROOT.parent/'报告/协同抗扰_20261215/全部试验.csv'
    rows=[]
    traces={}
    with file.open(encoding='utf-8-sig') as f:
        for old in csv.DictReader(f):
            if old['组别'] not in ('开发验证','冻结验证'):continue
            p=ROOT.parent/old['原始记录']
            cfg=meta(p,'初始参数与来源')
            assert cfg['研究实验配置']['未知扰动控制']['版本']==10
            np.testing.assert_allclose(cfg['执行器模型']['逐机可用推力上限_牛'],931.95)
            seed=int(old['阵风种子'])
            row,z=inspect(p,'E10原调速',seed)
            assert np.isclose(row['位置峰值米'],float(old['位置峰值_米']))
            assert np.isclose(row['绳向峰值度'],float(old['绳向误差峰值_度']))
            row.update(旧全项通过=old['通过'],旧异常=old['异常'],原始记录=old['原始记录'])
            rows.append(row)
            print(seed,old['通过'],row['首次位置超限秒'],row['首次绳向超限秒'],flush=True)
            traces[seed]=z
    assert len(traces)==len(rows)==16
    save(OUT/'原调速十六场复核.csv',rows)
    plot(traces)
    # 133.50 s is the last common sample before the earliest observed threshold
    # violation. Chosen retrospectively, not an online trigger or test split.
    limits=[r[key] for r in rows for key in ('首次位置超限秒','首次绳向超限秒') if r[key] is not None]
    cutoff=min(limits)-.05
    history=[]
    for row in rows:
        z=traces[row['风场']]
        assert z[-1,0]>=cutoff
        history.append(dict(风场=row['风场'],全项通过=row['旧全项通过'],共同截止秒=cutoff,
            同时段标量峰值牛=rolling_peak(z[:,0],z[:,4],cutoff),
            同时段方向峰值牛=rolling_peak(z[:,0],z[:,5],cutoff),
            已记录标量峰值牛=rolling_peak(z[:,0],z[:,4],z[-1,0]),
            已记录方向峰值牛=rolling_peak(z[:,0],z[:,5],z[-1,0])))
    save(OUT/'原调速统一窗口复核.csv',history)


def plot(traces):
    from centroid_report import plt
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False})
    fig,axes=plt.subplots(3,1,figsize=(10,7.5),sharex=True,layout='constrained')
    for seed in (7241,7246,7250,8533,8536):
        z=traces[seed]
        for i,a in enumerate(axes):
            a.plot(z[:,0],z[:,i+1],label=str(seed))
    for a,y,limit in zip(axes,('位置误差（米）','绳向误差（度）','中心间距（米）'),(.5,10.,4.5)):
        a.axhline(limit,ls='--',color='black',lw=1.)
        a.set(ylabel=y,xlim=(123,147))
        a.grid(alpha=.2)
        a.relim()
        mask=[line.get_ydata()[(line.get_xdata()>=123)&(line.get_xdata()<=147)] for line in a.lines[:5]]
        vals=np.concatenate(mask)
        a.set_ylim(min(vals.min(),limit)*.95-.03,max(vals.max(),limit)*1.15)
    axes[0].legend(ncol=5,fontsize=8)
    axes[2].set_xlabel('任务时间（秒）')
    fig.suptitle('正常动力 E10 原调速 · 7241 与四次中止对照（局部放大）')
    fig.savefig(OUT/'原调速失效时序.png',dpi=150)
    plt.close(fig)


if __name__=='__main__':historical()
