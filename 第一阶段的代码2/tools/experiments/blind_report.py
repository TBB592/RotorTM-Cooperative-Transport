"""Offline-only checks. Simulation truth is read after run completion."""
import argparse
import hashlib
import json
import sys
from pathlib import Path
import numpy as np
import csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
import project_paths
from large_transport_replay import write_replay
DATA=ROOT.parent/'数据/05_其他实验/未知扰动'
REPORT=ROOT.parent/'报告/未知扰动三机_20261213'
norm=np.linalg.norm


def read(folder,name):
    return json.loads((folder/(name+'.json')).read_text(encoding='utf-8-sig'))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def evaluate(folder):
    def table(name):
        with (folder/(name+'.csv')).open(encoding='utf-8-sig') as stream:
            if name=='未知扰动反馈':
                reader=csv.reader(stream)
                next(reader)
                return np.array([row[:9]+[float(row[9]=='有效')]+row[10:] for row in reader],float)
            return np.loadtxt(stream,delimiter=',',skiprows=1,ndmin=2)
    case=read(folder,'初始参数与来源')
    summary=read(folder,'结果摘要')
    checks=read(folder,'阶段统一验收')
    x=table('中文采样数据')
    has_log=(folder/'未知扰动反馈.csv').exists()
    if has_log:
        log=table('未知扰动反馈')
        log=log[log[:,0]>=0]
    air=table('分部气动')
    force=table('廊道扰动与几何检查')
    controls=table('执行器请求与实际')
    tilt=max(np.degrees(np.arccos(np.clip(1-2*(x[:,i+7]**2+x[:,i+8]**2),-1,1))).max() for i in (18,36,54))
    t=x[:,0]
    err=norm(x[:,1:4]-x[:,4:7],axis=1)
    vel=x[:,12:15]
    acc=np.gradient(vel,t,axis=0)
    jerk=np.gradient(acc,t,axis=0)
    if not has_log:
        # B has no observer. Unavailable estimates must not be reported as zero.
        log=np.full((len(t),27),np.nan)
        log[:,0]=t
    overhead=log[:,-1]*1000
    use=log[:,-5]
    speed=log[:,-3]
    extra=norm(log[:,16:19],axis=1)
    wind=norm(air[:,1:22].reshape(-1,7,3),axis=2).max(axis=1)
    # Truth sampled every 50 ms. Integrate its piecewise-linear interpolant
    # over the same delayed window as the observer (no controller access).
    width=case['研究实验配置'].get('未知扰动控制',{}).get('观测窗_秒',.2)
    end=log[:,1]-2.
    good=(end>=width)&(end<=force[-1,0])&(log[:,9]==1)
    avg=np.stack([np.interp(end[good,None]+np.linspace(-width,0,round(width/.01)+1)[1:],
                              force[:,0],force[:,i]).mean(axis=1) for i in (1,2,3)],axis=1)
    residual=norm(log[good,10:13]-avg,axis=1)
    line=table('挂点测力反馈')
    tensions=norm(line[:,1:10].reshape(-1,3,3),axis=2)
    extra_checks=dict(无人机倾角=tilt<=30.,时限=t[-1]<=300.,无碰撞=force[:,7].max()==0,
                      无松绳=summary['松紧切换事件数']==0,拉力下限=checks['最小实际拉力_牛']>.5,
                      机间距=checks['最小机间距离_米']>4.5)
    fails=[k for k,v in {**checks['各项'],**extra_checks}.items() if not v]
    summary_row=dict(工况=folder.parent.name,运行=folder.name,通过=bool(checks['通过'] and not fails),
        失败项='、'.join(fails),异常=summary['异常'],时间_秒=t[-1],位置峰值_米=err.max(),
        峰值时刻_秒=t[err.argmax()],位置RMSE_米=np.sqrt(np.mean(err**2)),
        环境风速峰值_米每秒=wind.max(),最低进度速率=speed.min(),附加估计峰值_牛=extra.max(),
        外力估计RMSE_牛=np.sqrt(np.mean(residual**2)) if len(residual) else None,最大单机倾角_度=tilt,
        最大载荷倾角_度=x[:,7].max(),绳向误差峰值_度=checks['绳向误差峰值_度'],
        最小间距_米=checks['最小机间距离_米'],张力下限_牛=checks['最小实际拉力_牛'],
        张力模峰值_牛=tensions.max(),最大绳间张力差_牛=np.ptp(tensions,axis=1).max(),
        最小推力余量_牛=case['统一基准']['单机预算_牛'][0]-controls[:,1:4].max(),
        硬裁剪周期数=summary['执行器硬裁剪周期数'] if '执行器硬裁剪周期数' in summary else
        sum(checks['执行器记录'][k] for k in ['总推力限幅周期数','力矩限幅周期数']),
        峰值加速度=norm(acc,axis=1).max(),峰值加加速度=norm(jerk,axis=1).max(),
        控制平均毫秒=overhead.mean(),控制P99毫秒=np.percentile(overhead,99),超10毫秒周期数=int((overhead>10).sum()) if has_log else None,
        请求与执行SHA256=digest(folder/'执行器请求与实际.csv'),状态与参考SHA256=digest(folder/'中文采样数据.csv'))
    return summary_row,[(t,err),(air[:,0],wind),(log[:,0],extra),(log[:,0],speed),(log[:,0],100*use)]


def report(folders,out):
    out.mkdir(exist_ok=True,parents=True)
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','Noto Sans CJK SC','DejaVu Sans'],
                         'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False})
    fig,axs=plt.subplots(5,1,figsize=(12,10),sharex=True,constrained_layout=True)
    rows=[]
    if len(folders)>4:
        raise ValueError('每张图最多四组')
    for folder,color,style in zip(folders,['#213950','#e49627','#008881','#bc4152'],['-','--','-','-']):
        row,series=evaluate(folder)
        rows.append(row)
        print(row['工况'],row['通过'],row['时间_秒'],row['位置峰值_米'],row['绳向误差峰值_度'],row['最低进度速率'],row['异常'])
        for ax,(time,values) in zip(axs,series):
            ax.plot(time,values,color=color,label=row['工况'],linestyle=style,lw=1.25)
        if not (folder/'山地运输回放.html').exists():
            write_replay(folder)
    axs[0].axhline(.5,color='#999999',ls=':')
    axs[0].legend(ncol=4,loc='upper left')
    axs[0].set_title('三机山地路线   |   仅使用测量反馈的抗扰候选',loc='left',size=16)
    for ax,label in zip(axs,['载荷位置误差 (m)','各部件最大风速 (m/s)','附加扰动估计 (N)','路径进度速率','推力或力矩利用率 (%)']):
        ax.set_ylabel(label)
        ax.grid(alpha=.18)
    axs[-1].set_xlabel('运输时间 (s)     风速来自仿真记录，仅用于事后评价。进度速率 1 对应等速重定时基准。')
    fig.savefig(out/'反馈对照.png',dpi=155)
    plt.close(fig)
    with (out/'逐项核验.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    by_case={f.parent.name:f for f in folders}
    if {'静风','误报'}<=by_case.keys():
        a,b=by_case['静风'],by_case['误报']
        cfg=[read(d,'初始参数与来源') for d in (a,b)]
        assert all(c['研究实验配置']['全系统气动']['风廊风速倍率']==0 for c in cfg)
        assert [c['研究实验配置']['风区预瞄']['先验横风_米每秒'] for c in cfg]==[0.,6.3]
        assert cfg[0]['随机种子']==cfg[1]['随机种子']
        for name in ['执行器请求与实际.csv','中文采样数据.csv','挂点测力反馈.csv','分部气动.csv']:
            if digest(a/name)!=digest(b/name):
                raise RuntimeError('误报试验有差异 '+name)
        print('静风和6.3 m/s误报的全周期请求、执行及采样状态完全一致')


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--run',type=int,default=1)
    cli.add_argument('--cases',nargs='+',default=['静风','误报','风廊','强风'])
    args=cli.parse_args()
    report([next((DATA/name).glob('第%04d次*'%args.run)) for name in args.cases],
           REPORT/('第%04d次'%args.run))
