"""Offline only. Compare native whole-flight traces and independently check actuator logs."""
import argparse
import csv
import json
import os
from pathlib import Path
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
import project_paths
from blind_report import plt,evaluate,write_replay,digest,read,DATA
from week2_report import BASE as PREVIOUS,matrix,mixed
from reserve_trials import CASES,FIRST,KIND,spec

BASE=DATA.parent/KIND
OUT=ROOT.parent/'报告/三四周抗扰_20261214'
norm=np.linalg.norm
REFS={'基线1':'标量风廊','基线2':'标量复核','基线静风':'标量静风'}


def save(path,rows):
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        fields=list(dict.fromkeys(k for row in rows for k in row))
        writer=csv.DictWriter(f,fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def summarize(name,f):
    info=read(f,'初始参数与来源')
    result=read(f,'结果摘要')
    settings=info['研究实验配置']
    gate=settings['未知扰动控制']
    row,_=evaluate(f)
    row['工况']=name
    end=read(f,'阶段统一验收')['终点验收']
    for metric in ('末3秒最大位置误差_米','末3秒最大完整姿态误差_度','末3秒最大速度_米每秒','终点条件通过'):
        row[metric]=end.get(metric)
    row['测量种子']=info['随机种子']
    row['阵风种子']=info['任务']['环境']['廊道扰动']['随机阵风']['种子']
    row['参数摘要']=digest(f/'初始参数与来源.json')
    row['原始记录']=str(f.relative_to(ROOT.parent))
    x=matrix(f,'中文采样数据')
    log,status=mixed(f,'未知扰动反馈',[9])
    act=matrix(f,'执行器请求与实际')
    force=matrix(f,'廊道扰动与几何检查',range(4))
    air=matrix(f,'分部气动',range(4))
    t=x[:,0]
    ix=np.rint((t+2)*100).astype(int)
    vec=x[:,1:4]-x[:,4:7]
    err=norm(vec,axis=1)
    wind=np.interp(t,air[:,0],norm(air[:,1:4],axis=1))
    exposed=wind>.1
    if exposed.any():
        truth=np.column_stack([np.interp(t,force[:,0],z) for z in force[:,1:].T])
        valid=exposed&(status[ix,0]=='有效')
        row.update(风区实测时长_秒=exposed.sum()*.05,箱体处峰值风速_米每秒=wind.max(),
                有风时外力估计RMSE_牛=np.sqrt(np.mean(norm(log[ix[valid],10:13]-truth[valid],axis=1)**2)),
                有风时位置RMSE_米=np.sqrt(np.mean(err[exposed]**2)),风区平均参考速度_米每秒=norm(x[exposed,15:18],axis=1).mean())
    row.update(方向X绝对峰值_米=abs(vec[:,0]).max(),方向Y绝对峰值_米=abs(vec[:,1]).max(),
               方向Z绝对峰值_米=abs(vec[:,2]).max(),松紧切换次数=result['松紧切换事件数'],
               位置超限采样数=int((err>.5).sum()),终点速度_米每秒=norm(x[-1,12:15]),终点位置误差_米=err[-1],
               终点完整姿态误差_度=np.degrees(2*np.arccos(np.clip(abs(x[-1,8])/norm(x[-1,8:12]),0.,1.))))
    limits=np.array(info['统一基准']['单机预算_牛'])
    raw=act[:,1:4]
    n=min(len(act),len(log))
    # Moment limits are the diagonal of body inertia times nominal angular acceleration.
    inertia=np.asarray(info['统一基准']['机体惯量'])
    moment_limits=np.diagonal(inertia,axis1=1,axis2=2).ravel()*settings['执行器']['假设角加速度预算_弧度每二次方秒']
    row['已下发力矩最大利用率']=np.max(abs(act[:,10:19])/moment_limits)
    row['实际峰值张力向量模_牛']=row['张力模峰值_牛']
    reference=read(next((PREVIOUS/'标量风廊').glob('第0001次*')),'初始参数与来源')
    ok=dict(上游源码固定=info['上游源码SHA256']==reference['上游源码SHA256'] and result['上游源码未改变'],
        控制快照完整=all(digest(f/'控制源码快照'/k)==v for k,v in info['外部控制源码SHA256'].items()),
        动力基准固定=info['统一基准']==reference['统一基准'] and info['执行器模型']==reference['执行器模型'],
        周期正确=info['控制周期_秒']==.01 and info['物理积分步_秒']==.005,
        控制对齐=n==len(log)==len(act) and np.allclose(log[:n,0]+2,act[:n,0],rtol=0,atol=1e-8),
        物理输出对齐=np.allclose(t,log[ix,0],atol=1.e-8,rtol=0),
        已下发力矩合规=row['已下发力矩最大利用率']<=1.+1.e-9,
        原始推力合规=bool(np.all(raw>=0) and np.all(raw<=limits)),
        到达前严格前进=bool(np.all(np.diff(log[:,23])[(log[:-1,0]>=0)&(log[:-1,23]<gate["参考秒"])]>0.) and np.all(np.diff(log[:,23])>=0.)),
        时延同步=bool(np.allclose(log[4:,0]+2-log[4:,1],.04,rtol=0,atol=1.e-8)),
        执行响应=bool(np.allclose(act[1:,7:10]-act[:-1,7:10],
            np.clip(-np.expm1(-.01/.05)*(act[1:,4:7]-act[:-1,7:10]),-30.,30.),rtol=0,atol=1.e-8)))
    if name in CASES:
        job=spec(name)
        ok['种子与配置']=row['测量种子']==job.seed and row['阵风种子']==job.wind_seed and gate==job.case_config['未知扰动控制']
    axdelta=np.zeros(len(log))
    if gate.get('余量控制'):
        a=matrix(f,'余量与张力分配')
        k=min(len(a),n)
        is_fresh=(status[:k,0]=='有效')
        step=a[:k,6:9]
        after=a[:k,12:15]
        if gate['余量控制'].get('力矩预算比例'):
            measured=np.max(abs(act[:k,10:19]/moment_limits).reshape(-1,3,3),axis=2)
            error=abs(a[1:k,18:21]-measured[1:]).max()
            ok['姿态预算复算']=error<1e-6
            row['力矩比预测最大差']=error
            row['回溯前峰值力矩比']=a[:k,15:18].max()
            row['回溯介入帧数']=int(np.sum(np.any(abs(a[:k,15:18]-a[:k,18:21])>1e-9,axis=1)))
        before=a[:k,3:6]
        predicted=log[:k,3:6]+a[:k,9:12]
        axdelta[:k]=abs(step).max(axis=1)
        rejected=(len(a)==n+1 and '原生姿态环请求超预算' in (row['异常'] or '')
                  and abs(a[-1,0]-log[-1,0]-.01)<1e-8)
        row['未执行的末帧数']=len(a)-n
        row['保护停止时刻_秒']=a[-1,0] if rejected else None
        ok.update(分配同步=(len(a)==n or rejected) and np.allclose(a[:k,0],log[:k,0],atol=1e-8,rtol=0),
            最终推力重建=np.allclose(limits-before+step,raw[:k],atol=1.e-8,rtol=0),
            余量重建=np.allclose(after,limits-raw[:k],atol=1.e-8,rtol=0),
            预测张力保护=np.all(predicted[is_fresh]>=(log[:k,3:6][is_fresh]+.5)*.5-1e-8))
        row.update(轴向修正峰值_牛=abs(step).max(),修正前最小余量_牛=before.min(),预测最小张力_牛=predicted[is_fresh].min(),
            余量约束附近帧数=int((after.min(axis=1)<=.01*limits[0]+1.e-8).sum()),
            修正激活帧数=int((abs(step).max(axis=1)>1.e-6).sum()))
    checks=dict(工况=name,复核通过=all(ok.values()),复核不符项='、'.join(k for k,v in ok.items() if not v),**ok)
    if not (f/'山地运输回放.html').exists():
        write_replay(f)
    return row,checks,(t,err,log[:,0],log[:,24],np.min(limits-raw,axis=1),axdelta,vec,wind)


def charts(out,data):
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','Noto Sans CJK JP','DejaVu Sans'],
                         'axes.unicode_minus':False,'font.size':10})
    fig,axs=plt.subplots(2,2,figsize=(12,7),layout='constrained',sharex='col')
    for j,seed in enumerate(('1','2')):
        for label,c,style in [('基线','#737880','--'),('分向','#ad77b1',':'),('仅调速','#c36a21','-'),
                              ('仅分配','#306bb3','-'),('联合','#008465','-')]:
            t,e,s,rate,*_=data[label+seed]
            for ax,x,y in [(axs[0,j],t,e),(axs[1,j],s,rate)]:
                ax.plot(x,y,label=label,color=c,ls=style,lw=2 if label=='联合' else 1.15)
        axs[0,j].set(title='开发种子 '+str(6099+int(seed))+'   |   风廊附近局部放大',ylabel='载荷实际与参考的距离（米）')
        axs[0,j].axhline(.5,color='#b6363a',lw=1,ls='--',label='0.5 米上限')
        axs[1,j].set(xlabel='任务时间（秒）',ylabel='参考进度速率（无量纲）')
        for ax in axs[:,j]:
            ax.grid(alpha=.2)
            ax.set_xlim(120,151)
            ax.set_ylim(bottom=0)
        axs[0,j].legend(ncol=2,fontsize=8)
    fig.savefig(out/'风廊模块对照.png',dpi=160)
    plt.close(fig)
    fig,axs=plt.subplots(3,1,figsize=(10,8),layout='constrained',sharex=True)
    for i,c in enumerate(['#0a8569','#296cba','#c77a20','#925798']):
        key='联合'+str(i+1)
        if key not in data:
            continue
        t,e,s,r,margin,correction,vec,wind=data[key]
        for ax,x,y in zip(axs,(t,s,s),(e,correction,margin)):
            ax.plot(x[:len(y)],y,label=str(6100+i),color=c,lw=1.25)
    axs[0].set(title='联合控制   |   普通风廊开发种子，局部放大',ylabel='载荷位置误差（米）')
    axs[0].axhline(.5,color='#a3413a',ls='--',label='0.5 米上限')
    axs[0].legend(ncol=5,fontsize=9)
    axs[1].set_ylabel('最大轴向推力修正绝对值（牛）')
    axs[2].set(xlabel='任务时间（秒）',ylabel='最小单机推力余量（牛）')
    for ax in axs:
        ax.set_xlim(120,151)
        ax.grid(alpha=.2)
        ax.set_ylim(bottom=0)
    fig.savefig(out/'联合控制与余量.png',dpi=160)
    plt.close(fig)


def index(out,rows):
    lines=['# 原始数据与回放','',
           '基线 1、2 和基线静风来自上一轮。其他为本轮全航程尝试。实际值均取对应日志，未完成的数值只覆盖停止前。','',
           '|工况|种子|时间 s|位置峰值 m|位置 RMSE m|绳向峰值 °|载荷倾角 °|最小机距 m|最小余量 N|验收|资料|',
           '|---|---|---:|---:|---:|---:|---:|---:|---:|---|---|']
    for r in rows:
        path=ROOT.parent/r['原始记录']
        d=Path(os.path.relpath(path,out)).as_posix()
        links=[]
        for k,s in [('回放','山地运输回放.html'),('配置','初始参数与来源.json'),('验收','阶段统一验收.json'),
                    ('日志','未知扰动反馈.csv'),('分配','余量与张力分配.csv')]:
            if (path/s).exists():
                links.append(f'[{k}]({d}/{s})')
        fields=['时间_秒','位置峰值_米','位置RMSE_米','绳向误差峰值_度','最大载荷倾角_度','最小间距_米','最小推力余量_牛']
        cells=[r['工况'],r['测量种子']]+[f'{r[k]:.4f}' for k in fields]
        cells+=['通过' if r['通过'] else ' '.join(filter(None,[r['失败项'],r['异常']])), ' · '.join(links)]
        lines.append('|'+'|'.join(map(str,cells))+'|')
    (out/'仿真索引.md').write_text('\n'.join(lines)+'\n',encoding='utf8')


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--latest',action='store_true')
    cli.add_argument('--first',action='store_true')
    args=cli.parse_args()
    out=OUT/'最新复算' if args.latest else OUT
    out.mkdir(exist_ok=True,parents=True)
    records,checks,traces=[],[],{}
    cases=FIRST if args.first else CASES
    for name in [*REFS,*cases]:
        if name in REFS:
            folder=next((PREVIOUS/REFS[name]).glob('第0001次*'))
        elif args.latest:
            folder=sorted((BASE/name).glob('第*次*'))[-1]
        else:
            folder=next((BASE/name).glob('第0001次*'))
        row,check,traces[name]=summarize(name,folder)
        print(name,row['通过'],row['位置峰值_米'],row['失败项'],check['复核不符项'],flush=True)
        records.append(row)
        checks.append(check)
        save(out/'全航程验收.csv',records)
        save(out/'控制与余量复算.csv',checks)
    index(out,records)
    charts(out,traces)
    if '复验1' in traces:
        fig,axes=plt.subplots(2,2,figsize=(11,6.4),layout='constrained')
        for i,ax in enumerate(axes.ravel(),1):
            for label,color in [('联合','#7a8393'),('复验','#007e70')]:
                t,e=traces[label+str(i)][:2]
                ax.plot(t,e,lw=1.5,label=label,color=color)
            ax.axhline(.5,ls='--',color='#bc402f',label='0.5 米门槛')
            ax.set(xlim=(120,148),ylim=(0,.66),xlabel='任务时间（秒）',ylabel='载荷位置误差（米）',
                   title='开发种子 '+str(6099+i)+'   |   风廊局部放大')
            ax.grid(alpha=.2)
            ax.legend(fontsize=8,ncol=3,loc='upper right')
        fig.savefig(out/'联合控制复验.png',dpi=165)
        plt.close(fig)
    table={r['工况']:r for r in records}
    paired=[]
    for seed in ('1','2'):
        baseline=table['基线'+seed]
        for label in ('分向','仅分配','仅调速','联合'):
            r=table[label+seed]
            complete=not (r['异常'] or baseline['异常'])
            paired.append(dict(工况=r['工况'],种子=r['测量种子'],两组完成=complete,
                峰值下降百分比=100*(1-r['位置峰值_米']/baseline['位置峰值_米']) if complete else None,
                耗时增量_秒=r['时间_秒']-baseline['时间_秒'] if complete else None,
                位置RMSE变化_米=r['位置RMSE_米']-baseline['位置RMSE_米'] if complete else None,
                最小余量变化_牛=r['最小推力余量_牛']-baseline['最小推力余量_牛'] if complete else None))
    save(out/'同种子差值.csv',paired)
    if not all(c['复核通过'] for c in checks):
        raise SystemExit('存在复算不符项，请检查中止时的末帧和原始日志')


if __name__=='__main__':
    main()
