"""E16 native replay audit. Truth is read only after each job is closed."""
import csv
import hashlib
import json
from pathlib import Path
from unittest.mock import patch

import numpy as np
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
import support_report as prior
from impulse_budget_trial import DATA,KIND,ROOT

OUT=ROOT.parent/'报告'/KIND
MODES={'coupled':'联合反馈','payload':'仅载荷垂速','noSpatial':'关空间估计',
       'noSpacing':'关成对修正','constant':'固定时钟','noFormation':'关队形反馈',
       'noPressure':'关余量风险'}


def save_csv(name,rows):
    with (OUT/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def screen():
    path=DATA/'筛查'/'跨风场消融.csv'
    with path.open(encoding='utf-8-sig') as f:
        rows=list(csv.DictReader(f))
    if len(rows)!=84:return
    lookup={(r['风场种子'],r['倍率'],r['模式']):r for r in rows}
    assert len(lookup)==84
    summary=[]
    for m,title in MODES.items():
        for scale in ['0.6','0.7','0.8','1.0']:
            group=[lookup[(k,scale,m)] for k in ['7241','7247','7242']]
            def values(key):
                return np.array([float(r[key]) for r in group])
            done=values('到达末端')>0
            z=values('位置峰值米')[done]
            summary.append(dict(组别=title,风速倍率=scale,到达末端次数=int(done.sum()),
                         满足近似筛查次数=int(values('通过近似筛查').sum()),
                         首次违规或完成时包络进度中位秒=np.median(values('首次违规或结束的包络进度')),
                         完成样本位置峰值中位米=np.median(z) if z.size else '无完整样本',
                         样本数=len(group)))
    save_csv('近似消融汇总.csv',summary)


def impulse_check(folder,info,s,external,obs,pred,need,err):
    """Integrate measured velocity errors vs. logged forces. Post-flight only."""
    measured=np.loadtxt(folder/'挂点测力反馈.csv',delimiter=',',encoding='utf-8-sig',
                        skiprows=1,usecols=range(10))
    assert np.allclose(measured[:,0],pred[:,0]+2.)
    cable=measured[:,1:].reshape(-1,3,3).sum(axis=1)
    opts=info['参数']
    assert opts[27]==0. and opts[1]==1.
    used=obs.copy()
    spatial=pred[:,6:8]
    used[:,:2]+=opts[18]*spatial*np.maximum(0.,1.-1.5/np.maximum(1e-8,np.linalg.norm(spatial,axis=1)))[:,None]
    used*=np.minimum(1.,opts[13]/np.maximum(1e-6,np.linalg.norm(used,axis=1)))[:,None]
    series=np.linalg.norm(used[:,:2],axis=1)
    np.testing.assert_allclose(series,np.loadtxt(folder/'竖直支撑.csv',encoding='utf-8-sig',
                                skiprows=1,delimiter=',',usecols=3),atol=1e-6)
    events=[('全程记录峰值',int(np.argmax(err)))]
    if np.any(err>.5):
        events.append(('首次超差',int(np.argmax(err>.5))))
    rows=[]
    for name,k in events:
        for count in [10,20]:
            if k<count:continue
            sl=slice(need[k-count],need[k]+1)
            dt=s[k,0]-s[k-count,0]
            assert np.isclose(dt,count*.05)
            def change(left):
                return 45.*(s[k,left:left+2]-s[k-count,left:left+2])
            # m Delta(v - v_ref) = J(air - estimate) + J(cables + estimate) - m Delta v_ref.
            aero=np.trapezoid(external[k-count:k+1,:2],dx=.05,axis=0)
            est=np.trapezoid(used[sl,:2],dx=.01,axis=0)
            response=np.trapezoid(cable[sl,:2],dx=.01,axis=0)
            error=change(12)-change(15)
            for i,a in enumerate('XY'):
                rows.append(dict(事件=name,秒=s[k,0],窗口秒=dt,轴=a,
                          速度误差变化乘质量牛秒=error[i],
                          外力减估计牛秒=(aero-est)[i],
                          实际绳合力减期望牛秒=(response+est-change(15))[i],
                          积分闭合残差牛秒=(change(12)-aero-response)[i]))
    save_csv(folder.parent.name+'冲量分解.csv',rows)


def check(folder):
    def read(name):
        return json.loads((folder/(name+'.json')).read_text(encoding='utf8'))
    def tab(name):
        return np.loadtxt(folder/(name+'.csv'),encoding='utf-8-sig',skiprows=1,delimiter=',',ndmin=2)
    info=read('支撑试验')
    cfg=read('初始参数与来源')
    caps=np.full(3,931.95)
    caps[info['衰减机号']-1]*=.85
    np.testing.assert_allclose(cfg['执行器模型']['逐机可用推力上限_牛'],caps,atol=1e-8,rtol=0)
    assert cfg['研究实验配置']['全系统气动']['风廊风速倍率']==info['倍率']
    assert cfg['研究实验配置']['未知扰动控制']['配置']==info['参数']
    a=tab('执行器请求与实际')
    pred=tab('支撑与机距预测')
    s=tab('中文采样数据')
    b=tab('竖直支撑')
    assert np.isfinite(pred).all() and np.allclose(pred[:,0],b[:,0])
    assert np.allclose(pred[:,-1],b[:,-1])
    assert cfg['控制周期_秒']==.01 and cfg['物理积分步_秒']==.005
    assert np.max(b[:,4:7])<792.1575 and np.min(b[:,4:7])>0
    # A pre-actuation rejection may have one unexecuted controller sample.
    # Keep it as a failure, and do not introduce an invented actuator command.
    if len(a)!=len(b):
        assert read('结果摘要')['异常'] and len(b)==len(a)+1
        raise ValueError('终止前有未执行指令，须另行审计')
    with patch.object(prior,'OUT',OUT):
        row,(t,err,sep,_,ms)=prior.read(folder)
    need=np.searchsorted(b[:,0].round(6),t.round(6))
    assert np.allclose(t,b[need,0])
    full=read('阶段统一验收')
    finish=full['终点验收']
    xyz=s[:,1:4]-s[:,4:7]
    near=(t>=135)&(t<=170)
    # Force comparison uses the same definition as the observer target:
    # aerodynamic load at the payload, including the payload half of cable drag.
    air=tab('分部气动')
    q=np.searchsorted(air[:,0].round(6),t.round(6))
    assert np.allclose(air[q,0],t)
    forces=air[q,43:64].reshape(-1,7,3)
    external=forces[:,0]+.5*forces[:,4:].sum(axis=1)
    obs=np.loadtxt(folder/'未知扰动反馈.csv',encoding='utf-8-sig',delimiter=',',skiprows=1,usecols=[10,11,12])
    # Both predictive lead and corridor truth are retained as distinct series.
    impulse_check(folder,info,s,external,obs,pred,need,err)
    energy=np.sum((external[near,:2]-obs[need[near],:2])**2,axis=1)
    np.savetxt(OUT/(folder.parent.name+'受力与预测.csv'),
               np.c_[t,external,obs[need],pred[need,1:8],b[need,3],b[need,-1],b[need,-2]],
               delimiter=',',fmt='%.7f',encoding='utf-8-sig',comments='',
               header='秒,载荷外力真值X牛,载荷外力真值Y牛,载荷外力真值Z牛,冲量估计X牛,冲量估计Y牛,冲量估计Z牛,候选姿态支撑差额牛,预测水平机距米,速度缺口米每秒,质心垂速偏差米每秒,风险,空间残差X牛,空间残差Y牛,含空间修正水平模牛,时钟目标,时钟倍率')

    axis=np.argmax(err)
    pos=(pred[:,2]<4.85)
    row.update(方案=MODES[info['模式']],风速倍率=info['倍率'],衰减机号=info['衰减机号'],
               水平冲量估计局部均方根牛=np.sqrt(energy.mean()) if energy.size else None,
               最小实际上限减请求牛=np.min(caps-a[:,1:4]),
               实际覆盖秒=t[-1],最低速率=b[:,-2].min(),
               终点合格=finish['终点条件通过'],位置峰值时刻秒=t[axis],
               峰值时X米=xyz[axis,0],峰值时Y米=xyz[axis,1],峰值时Z米=xyz[axis,2],
               最大高度误差米=max(abs(xyz[:,2])),
               最低预测水平机距米=min(pred[:,2]),支撑差额为负周期数=int(sum(pred[:,1]<0)),
               预测机距不足4米85周期数=int(sum(pos)),
               全程实测超时次数=int(sum(ms>10)),
               参考轨迹摘要=hashlib.sha256(s[:,4:7].tobytes()).hexdigest(),
               实际状态摘要=hashlib.sha256(s.tobytes()).hexdigest())
    np.savetxt(OUT/(folder.parent.name+'逐秒计算耗时.csv'),
               np.c_[b[::100,0],np.maximum.reduceat(ms,np.arange(0,len(ms),100))],
               delimiter=',',fmt='%.6f',header='区间起始秒,区间最大毫秒',comments='',encoding='utf-8-sig')
    return row,(t,err,sep,xyz,b,pred,near,ms)


def draw(results):
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False})
    fig,axes=plt.subplots(2,2,figsize=(12,7),layout='constrained')
    seen=set()
    for row,(t,e,sep,xyz,b,p,near,ms) in results:
        if row['实际状态摘要'] in seen:continue
        seen.add(row['实际状态摘要'])
        label=row['方案']+' · '+str(row['风速倍率'])+' 倍'
        show=(b[:,0]>=135)&(b[:,0]<=170)
        for ax,x,y in zip(axes.flat,[t[near],t[near],t[near],b[show,0]],
                        [e[near],xyz[near,2],sep[near],b[show,-2]]):
            ax.plot(x,y,lw=1.6,label=label)
    for ax,title,limit in zip(axes.flat,['位置误差模（米）','实际高度减参考高度（米）','三机最小间距（米）','时钟相对速率'],[.5,0.,4.5,None]):
        ax.set(title=title,xlabel='任务时间（秒）',xlim=(135,170))
        if limit is not None:ax.axhline(limit,color='#912421',ls='--',lw=1)
        ax.grid(alpha=.23)
    axes[0,0].legend(fontsize=8)
    fig.suptitle('单机降额 15% · 135–170 秒局部对比  |  相同轨迹只画一次，停算后不补点')
    fig.savefig(OUT/'风廊局部.png',dpi=150)
    plt.close(fig)


def align(results):
    # The old protection stop censors E15. Only compare up to the same path point.
    folder=next(prior.DATA.glob('首轮_单机1_风速1/第*'))
    def table(path):
        s=np.loadtxt(path/'中文采样数据.csv',encoding='utf-8-sig',delimiter=',',skiprows=1)
        p=s[:,18:].reshape(-1,3,18)[:,:,:3]
        sep=np.linalg.norm(p-np.roll(p,1,axis=1),axis=2).min(axis=1)
        e=np.linalg.norm(s[:,1:4]-s[:,4:7],axis=1)
        return s,e,sep
    old=table(folder)
    end=old[0][-1,4]
    def summarize(key,values):
        s,e,sep=values
        assert np.all(np.diff(s[(s[:,4]>200)&(s[:,4]<220),4])>=-1.e-6)
        k=np.flatnonzero(s[:,4]<=end+1.e-8)[-1]
        cross=np.flatnonzero(e>.5)
        return dict(组别=key,区间末参考X米=s[k,4],至此用时秒=s[k,0],
                 共段峰值米=e[:k+1].max(),共段最小机距米=sep[:k+1].min(),
                 首次超半米时参考X米=s[cross[0],4] if len(cross) else '',
                 全记录峰值米=e.max(),全记录末时刻秒=s[-1,0])
    rows=[summarize('E15',old)]
    for row,_ in results:
        if row['风速倍率']==1. and row['衰减机号']==1:
            rows.append(summarize(row['试验'],table(ROOT.parent/row['原始记录'])))
    save_csv('相同路径进度对照.csv',rows)


def main():
    OUT.mkdir(exist_ok=True,parents=True)
    results=[]
    for path in sorted(DATA.glob('*/第*/支撑试验.json')):
        result=check(path.parent)
        results.append(result)
        row=result[0]
        print(row['试验'],row['通过'],round(row['最大误差米'],4),row['超10毫秒次数'])
    if results:
        save_csv('逐次审计.csv',[r for r,_ in results])
        draw(results)
    screen()
    if results:
        align(results)


if __name__=='__main__':main()
