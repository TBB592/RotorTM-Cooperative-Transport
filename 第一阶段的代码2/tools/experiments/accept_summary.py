"""Paired contrasts, first-clip counterfactual and plots; no simulator feedback."""
import csv
import json
from pathlib import Path
import numpy as np
from accept_trial import DATA,OUT,ROOT,NAME,digest
from plan_grade_report import frozen,table,save,clipping,first_time,initial,ratios,GRADES
from centroid_report import plt

plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False,
                     'axes.spines.right':False,'axes.spines.top':False})

def read(p):
    with p.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))

def summarize():
    path=ROOT.parent/'报告/五六周固定分配十场_20261222/固定进度二十次验收.csv'
    originals={int(r['风场']):r for r in read(path) if r['组别']=='D'}
    trials=read(OUT/'完整闭环验收.csv')
    assert len(trials)==16
    assert len(set(r['原始记录'] for r in trials))==16
    points=[]
    limits=[]
    for r in trials:
        if r['方案']!='前导' or r['预算']!='原预留':continue
        seed=int(r['风场'])
        ref=originals[seed]
        p=ROOT.parent/r['原始记录']
        log=table(p,'执行器请求与实际')
        assert np.all(initial(log)<931.95*.85)
        assert not int(r['推力裁剪周期']) and not int(r['力矩裁剪周期'])
        for level,index in GRADES:
            caps=np.array(ratios(level,index))*931.95
            hit=first_time(log[:,0]-2.,clipping(log,caps))
            limits.append(dict(风场=seed,档位=level,机号=index,到末记录前会触限=hit is not None,
                  首次触限秒=hit,记录末秒=log[-1,0]-2.,标称通过且无触限=hit is None and r['轨迹约束通过']=='True'))
        a=table(p,'中文采样数据')
        b=table(frozen(seed),'中文采样数据')
        m=min(len(a),len(b))
        np.testing.assert_allclose(a[:m,0],b[:m,0],atol=1.e-8)
        def peak(x):
            return np.linalg.norm(x[:m,1:4]-x[:m,4:7],axis=1).max()
        points.append(dict(风场=seed,原通过=ref['全项通过'],候选通过=r['轨迹约束通过'],共同截止秒=a[m-1,0],
                  原位置峰值米=peak(b),候选位置峰值米=peak(a),峰值变化米=peak(a)-peak(b),
                  原全程绳向度=ref['绳向峰值度'],候选已记录绳向度=r['绳向峰值度'],
                  原机距米=ref['最小机距米'],候选机距米=r['最小机距米'],
                  原均方根米=ref['位置RMSE米'],候选均方根米=r['位置均方根米'],中止原因=r['中止原因']))
    assert sorted(p['风场'] for p in points)==list(range(7241,7251))
    save(OUT/'正常动力十对.csv',points)
    save(OUT/'候选不知机号首触限.csv',limits)
    fig,axes=plt.subplots(3,1,figsize=(11,8.2),sharex=True,layout='constrained')
    for ax,(k1,k2,ylabel,limit) in zip(axes,[('原位置峰值米','候选位置峰值米','位置峰值（米）',.5),
             ('原全程绳向度','候选已记录绳向度','绳向误差（度）',10.),('原机距米','候选机距米','最小机距（米）',4.5)]):
        for key,color,mark,label in [(k1,'#bf6e29','o','原分配'),(k2,'#006c72','s','预张与几何反馈')]:
            ax.plot([z['风场'] for z in points],[float(z[key]) for z in points],marker=mark,color=color,label=label)
        for z in points:
            if z['中止原因']: ax.scatter(z['风场'],float(z[k2]),marker='x',s=95,color='black',zorder=4)
        ax.axhline(limit,ls='--',color='#3a3936',lw=1.)
        ax.set_ylabel(ylabel)
        ax.set_ylim(bottom=0)
        ax.grid(alpha=.2)
    axes[0].legend(ncol=2,fontsize=9)
    axes[-1].set_xticks(range(7241,7251))
    axes[-1].set_xlabel('开发风场种子')
    fig.suptitle('普通动力固定进度 · 位置取共同时间，其他指标取各自已记录全段，叉号标记中止')
    fig.savefig(OUT/'十场对照.png',dpi=145)
    plt.close(fig)

def climb():
    rows=read(OUT/'爬升收支.csv')
    fig,axes=plt.subplots(2,1,figsize=(10,6),sharex=True,layout='constrained')
    for tag,c in [('正常','#146772'),('保守八五','#b55632')]:
        r=[z for z in rows if z['条件']==tag]
        t=np.array([float(z['秒']) for z in r])
        for ax,key in zip(axes,['高度误差米','质心竖向净力牛']):
            ax.plot(t,[float(z[key]) for z in r],label=tag,color=c,lw=1.5)
        if tag=='正常':
            axes[1].plot(t,[float(z['参考同加速需求牛']) for z in r],ls='--',lw=1.4,color='#3a3936',label='与箱体参考同加速度的需求')
    axes[0].axhline(-.5,color='#393939',ls='--',lw=1.)
    axes[0].set(ylabel='实际减参考高度（米）')
    axes[1].set(ylabel='竖向净力（牛）',xlabel='任务时间（秒）')
    for ax in axes:
        ax.set_xlim(114,133)
        ax.grid(alpha=.2)
        ax.legend(loc='lower left',ncol=3,fontsize=8)
    fig.suptitle('7241 爬升局部放大 · 原分配器及保守预算，保守组曲线在机距保护前结束')
    fig.savefig(OUT/'爬升收支.png',dpi=145)
    plt.close(fig)

def snapshot():
    manifest={}
    for p in [*sorted((ROOT/'tools/experiments').glob('accept_*.py')), ROOT/'src/control/accept_control.py',
              ROOT/'src/control/plan_box.py',ROOT/'tests/test_accept_allocation.py',
              *sorted((ROOT/'tools/experiments').glob('plan_*.py'))]:
        target=OUT/'本轮代码'/p.relative_to(ROOT)
        target.parent.mkdir(parents=True,exist_ok=True)
        target.write_bytes(p.read_bytes())
        manifest[p.relative_to(ROOT).as_posix()]=digest(target)
    (OUT/'代码摘要.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf8')

if __name__=='__main__':
    climb()
    summarize()
    snapshot()
