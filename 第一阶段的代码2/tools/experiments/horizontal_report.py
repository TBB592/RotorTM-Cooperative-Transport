"""Post-run audit. Aerodynamic and tension truth remain outside flight code."""
import csv
import json
import hashlib
from unittest.mock import patch
import numpy as np
import support_report as prior
from horizontal_trial import ROOT, DATA, KIND
from matplotlib import pyplot as plt
from impulse_forecast import ImpulseForecast

OUT=ROOT.parent/'报告'/KIND
LABELS={'joint':'联合反馈','noPrediction':'关闭新增预测注入','noTension':'关闭新增绳力修正','neither':'关闭两项'}


def save(name,rows):
    with (OUT/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def rms(v):
    return np.sqrt(np.mean(np.sum(v*v,axis=-1)))


def index(time,t):
    k=np.searchsorted(time.round(6),t.round(6))
    np.testing.assert_allclose(time[k],t,atol=1.e-7,rtol=0.)
    return k


def check(folder):
    def tab(n,cols=None):
        return np.loadtxt(folder/(n+'.csv'),encoding='utf-8-sig',delimiter=',',
                          skiprows=1,ndmin=2,usecols=cols)
    def read(n):
        return json.loads((folder/(n+'.json')).read_text(encoding='utf8'))
    info=read('支撑试验')
    cfg=read('初始参数与来源')
    caps=np.full(3,931.95)
    caps[info['衰减机号']-1]*=.85
    np.testing.assert_allclose(cfg['执行器模型']['逐机可用推力上限_牛'],caps,atol=1e-8,rtol=0)
    assert cfg['研究实验配置']['全系统气动']['风廊风速倍率']==info['倍率']
    assert cfg['研究实验配置']['未知扰动控制']['配置']==info['参数']
    assert cfg['控制周期_秒']==.01 and cfg['物理积分步_秒']==.005
    with patch.object(prior,'OUT',OUT):
        row,(t,e,sep,b,ms)=prior.read(folder)
    assert b[:,4:7].max()<=792.10000001 and b[:,4:7].min()>0.
    h=tab('水平预测与绳力')
    s=tab('中文采样数据')
    measured=tab('挂点测力反馈',range(10))
    slow=tab('未知扰动反馈',[10,11])
    assert h.shape==(len(b),27) and np.isfinite(h).all()
    np.testing.assert_allclose(h[:,0],b[:,0])
    np.testing.assert_allclose(measured[:,0],b[:,0]+2.,atol=1.e-7)
    np.testing.assert_allclose(np.linalg.norm(h[:,3:5],axis=1),b[:,3],atol=1.e-7)
    k=index(h[:,0],t)
    air=tab('分部气动')
    aero=air[index(air[:,0],t),43:64].reshape(-1,7,3)
    ext=aero[:,0,:2]+.5*aero[:,4:,:2].sum(axis=1)
    true=measured[:,1:].reshape(-1,3,3)
    goal=h[:,10:19].reshape(-1,3,3)
    residual=true-goal
    w=(t>=135.)&(t<=170.)
    ticks=(h[:,0]>=135.)&(h[:,0]<=170.)
    assert np.isclose(t[w][-1]-t[w][0],35.)
    xy=residual[:,:,:2].sum(axis=1)
    common=xy[:,None,:]/3.
    speed=np.linalg.norm(np.diff(h[:,3:5],axis=0),axis=1)*100.
    assert speed.max()<60.0001
    force_error=xy[k]+(ext-h[k,3:5])
    # Independent check against required resultant from centered reference derivative.
    need=45.*np.gradient(s[:,15:17],t,axis=0)-ext
    achieved=true[k,:,:2].sum(axis=1)
    finish=read('阶段统一验收')['终点验收']
    peak=e.argmax()
    delta=s[:,1:4]-s[:,4:7]
    row.update(模式=info['模式'],衰减机号=info['衰减机号'],终点合格=finish['终点条件通过'],
               峰值时刻秒=t[peak],峰值X米=delta[peak,0],峰值Y米=delta[peak,1],峰值Z米=delta[peak,2],
               最大高度误差米=max(abs(delta[:,2])),最低实际预算余量牛=np.min(caps-b[:,4:7]),
               实际状态摘要=hashlib.sha256(s.tobytes()).hexdigest(),
               同时达到保守预算秒=.01*np.sum(ticks&(b[:,4:7].min(axis=1)>=792.09999)),
               受限补偿占比=np.mean(speed[ticks[1:]]>59.999),
               单绳三维均方根牛=rms(residual[ticks]),单绳水平均方根牛=rms(residual[ticks,:,:2]),
               单绳差动水平均方根牛=rms((residual[:,:,:2]-common)[ticks]),
               水平合力跟踪均方根牛=rms(xy[ticks]),水平合力相对需求均方根牛=rms((achieved-need)[w]),
               参考差分复核偏差牛=rms((achieved-need-force_error)[w]))
    for j in range(3):
        row[f'第{j+1}绳水平均方根牛']=rms(residual[ticks,j,:2])
    learner=ImpulseForecast(10)
    shadow=np.array([learner.step(val) for val in slow])
    np.testing.assert_allclose(shadow[:,1],h[:,1:3],atol=1.e-6)
    for lead in (0,2,4):
        source=np.flatnonzero(w)
        source=source[source+lead<=source[-1]]
        for label,values in [('慢估计',slow),('快速预测',h[:,1:3]),('实际补偿',h[:,3:5]),('快速无外推',shadow[:,0]),('影子预测',shadow[:,2])]:
            row[f'{label}{50*lead}毫秒均方根牛']=rms(values[k[source]]-ext[source+lead])
    name=folder.parent.name
    np.savetxt(OUT/(name+'受力.csv'),np.c_[t,ext,slow[k],h[k,1:5],goal[k,:,:2].sum(axis=1),achieved,need],
               delimiter=',',fmt='%.7f',encoding='utf-8-sig',comments='',
               header='秒,外力X牛,外力Y牛,慢估计X牛,慢估计Y牛,快速预测X牛,快速预测Y牛,补偿X牛,补偿Y牛,目标绳合力X牛,目标绳合力Y牛,实际绳合力X牛,实际绳合力Y牛,参考加速度所需绳合力X牛,参考加速度所需绳合力Y牛')
    events=[('峰值',peak)]
    if (e>.5).any():
        events.append(('首次超差',np.argmax(e>.5)))
    rows=[]
    for event,j in events:
        for width in (10,20,40):
            if j<width:continue
            sl=slice(k[j-width],k[j]+1)
            aeroJ=np.trapezoid(ext[j-width:j+1],dx=.05,axis=0)
            compJ=np.trapezoid(h[sl,3:5],dx=.01,axis=0)
            trackJ=np.trapezoid(xy[sl],dx=.01,axis=0)
            cmdJ=np.trapezoid(goal[sl,:,:2].sum(axis=1),dx=.01,axis=0)
            desiredJ=45.*(s[j,15:17]-s[j-width,15:17])
            deltaJ=45.*(s[j,12:14]-s[j-width,12:14])
            for i,axis in enumerate('XY'):
                rows.append(dict(事件=event,时刻秒=t[j],窗口秒=width*.05,轴=axis,
                    速度误差变化乘质量牛秒=(deltaJ-desiredJ)[i],外力减补偿牛秒=(aeroJ-compJ)[i],
                    实际减目标绳合力牛秒=trackJ[i],目标合力与参考差分项牛秒=(cmdJ+compJ-desiredJ)[i],
                    闭合残差牛秒=(deltaJ-aeroJ-trackJ-cmdJ)[i]))
    save(name+'冲量核对.csv',rows)
    return row,(t,e,ext,h[k],achieved,need,goal[k,:,:2].sum(axis=1),delta)


def plot(results):
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False})
    fig,axs=plt.subplots(2,2,figsize=(13,7.8),layout='constrained')
    old=OUT.parent/'盲衰减联合预测_20261221'/'联合coupled_单机1_风速1时序.csv'
    if old.exists():
        a=np.loadtxt(old,delimiter=',',skiprows=1,encoding='utf-8-sig')
        axs[0,0].plot(a[:,0],a[:,4],label='E16',color='gray',ls='--')
    for row,(t,e,ext,h,achieved,need,goal,delta) in results:
        if row['衰减机号']!=1:continue
        axs[0,0].plot(t,e,label=LABELS[row['模式']],lw=1.6)
        if row['模式']!='joint':continue
        for i,c in enumerate('XYZ'):
            axs[0,1].plot(t,delta[:,i],label=c)
        axs[1,0].plot(t,ext[:,0],label='事后真值')
        axs[1,0].plot(t+.10,h[:,1],label='提前 100 ms 输出')
        axs[1,0].plot(t,h[:,3],label='限速后补偿')
        for v,name in zip((need,goal,achieved),('参考加速度所需','分配目标','实际绳合力')):
            axs[1,1].plot(t,v[:,0],label=name)
    axs[0,0].axhline(.5,color='firebrick',ls=':',label='验收限值')
    for ax,title in zip(axs.flat,['位置误差模（米）','联合反馈 · 实际减参考（米）',
                               '联合反馈 · 载荷水平外力 X（牛）','联合反馈 · 三绳合力 X（牛）']):
        ax.set_xlim(135,170)
        ax.set_xlabel('任务时间（秒）')
        ax.set_title(title)
        ax.grid(alpha=.2)
        ax.legend(fontsize=8,ncol=2)
    fig.suptitle('普通风廊局部放大 · 1 号机降额 15% · 各闭环独立调速')
    fig.savefig(OUT/'原生对比.png',dpi=165)
    plt.close(fig)


def diagnostics():
    d=DATA/'筛查'
    def rows(file):
        with (d/file).open(encoding='utf-8-sig') as f:
            return list(csv.DictReader(f))
    chains=rows('同进度配对.csv')
    assert len(chains)==12
    paired=rows('三风场配对.csv')
    assert len(paired)==48
    lqr=rows('降阶反馈.csv')
    assert len(lqr)==162
    save('同进度配对.csv',chains)
    save('三风场配对.csv',paired)
    save('降阶反馈.csv',lqr)
    seeds=['7241','7247','7242']
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False})
    fig,axes=plt.subplots(2,2,figsize=(12,7.6),layout='constrained')
    keys=['位置峰值米','绳向峰值度','实际减目标水平合力均方根牛','实际减需求水平合力均方根牛']
    for ax,key,title,limit in zip(axes.flat,keys,['全程位置误差峰值（米）','全程绳向误差峰值（度）',
                    '局部水平绳合力相对分配目标的 RMSE（牛）','局部水平绳合力相对物理需求的 RMSE（牛）'],[.5,10.,0.,0.]):
        for i,(mode,label) in enumerate(LABELS.items()):
            vals=[float(next(r for r in chains if r['种子']==seed and r['模式']==mode)[key]) for seed in seeds]
            ax.bar(np.arange(3)+(i-1.5)*.20,vals,.19,label=label)
        ax.set_xticks(np.arange(3),seeds)
        if limit:ax.axhline(limit,color='firebrick',ls='--')
        ax.set_title(title)
        ax.set_xlabel('开发风场种子')
        ax.grid(axis='y',alpha=.18)
    axes[0,0].legend(fontsize=8,ncol=2,loc='upper center')
    axes[0,0].set_ylim(0,2.65)
    fig.suptitle('同进度回放 · 近似模型 · 局部窗口为 135–170 秒')
    fig.savefig(OUT/'同进度对比.png',dpi=155)
    plt.close(fig)


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    completed=sorted(DATA.glob('*/第*/支撑试验.json'))
    results=[check(p.parent) for p in completed]
    if not results:raise ValueError('没有已封存结果')
    save('原生验收.csv',[r for r,_ in results])
    plot(results)
    diagnostics()
    for r,_ in results:
        print(r['试验'],r['最大误差米'],r['最大绳向误差度'],r['超10毫秒次数'],r['通过'])
    missing=[p.parent.parent.name for p in DATA.glob('*/第*/初始参数与来源.json')
             if not (p.parent/'支撑试验.json').exists()]
    (OUT/'未封存目录.txt').write_text('\n'.join(sorted(missing)),encoding='utf8')


if __name__=='__main__':
    main()
