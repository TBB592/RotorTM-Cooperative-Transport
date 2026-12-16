"""Offline audit for frozen E9. Report all cases, including rejected runs."""
from pathlib import Path
import json
import argparse
import csv
import numpy as np
from margin_trials import ROOT, CASES, POWER, SENSORS, DEV, UNSEEN, KIND, spec
from blind_pairs import statistics
from reserve_report import summarize, save, matrix, mixed, read, digest, plt, BASE as E8
from project_paths import source_file

BASE=E8.parent/KIND
OUT=ROOT.parent/'报告'/KIND
TOL=1.e-8


def close(a,b):
    return np.allclose(a,b,rtol=0,atol=TOL)


def audit(name,folder):
    job=spec(name)
    cfg=job.case_config
    sensor=cfg['标量测力']
    info=read(folder,'初始参数与来源')
    row,ok,trace=summarize(name,folder)
    reference=read(next((E8/'复验1').glob('第0001次*')),'初始参数与来源')
    frozen=read(OUT,'试验前冻结')['SHA256']
    ok['快照符合冻结版本']=all(frozen[source_file(k).relative_to(ROOT).as_posix()]==v
        for k,v in info['外部控制源码SHA256'].items())
    ok['种子与完整配置']=bool(info['研究实验配置']==cfg and row['阵风种子']==job.wind_seed and row['测量种子']==job.seed)
    # Only the selected plant ceiling changes. Do not confuse nominal headroom with
    # available margin, or requested thrust with lagged delivered thrust.
    nominal=np.array(reference['统一基准']['单机预算_牛'])
    actual=np.array(info['执行器模型']['逐机可用推力上限_牛'])
    factors=np.array(cfg['执行器']['可用推力比例'])
    ok['动力基准固定']=bool(info['统一基准']==reference['统一基准'] and close(nominal,931.95)
                          and close(actual,nominal*factors) and np.all(actual<=nominal))
    act=matrix(folder,'执行器请求与实际')
    cmd=act[:,1:4]
    limits=act[:,4:7]
    delivered=act[:,7:10]
    clips=(abs(cmd-limits)>1e-9).any(axis=1)
    torqueclips=(abs(act[:,10:19]-act[:,19:28])>1e-9).any(axis=1)
    # The historical gate covers transport through the last 20 Hz state.
    # Keep warm-up and any trailing emergency-stop frames in a separate total.
    aligned=(act[:,0]>=2.-TOL)&(act[:,0]<=2.+row['时间_秒']+TOL)
    gate=read(folder,'阶段统一验收')['执行器记录']
    ok['执行器裁剪复算']=bool(close(limits,np.clip(cmd,0.,actual))
        and gate['对齐控制周期数']==aligned.sum()
        and gate['总推力限幅周期数']==clips[aligned].sum()
        and gate['力矩限幅周期数']==torqueclips[aligned].sum()
        and read(folder,'结果摘要')['总推力裁剪次数']==clips.sum())
    row['验收对齐硬裁剪周期数']=row['硬裁剪周期数']
    row['硬裁剪周期数']=int((clips|torqueclips).sum())
    row['预热硬裁剪帧数']=int((clips|torqueclips)[act[:,0]<2.-TOL].sum())
    row['末采样后硬裁剪帧数']=int((clips|torqueclips)[act[:,0]>2.+row['时间_秒']+TOL].sum())
    margin=actual-cmd
    row['名义最小请求余量_牛']=row.pop('最小推力余量_牛')
    row.update(可用最小请求余量_牛=margin.min(),执行后最小余量_牛=(actual-delivered).min(),
        可用最小请求余量百分比=(margin/actual).min()*100.,推力硬裁剪帧=int(clips.sum()),力矩硬裁剪帧=int(torqueclips.sum()),
        首次推力硬裁剪任务秒=act[clips,0][0]-2 if clips.any() else None,
        位置达标且完成=bool(row['位置峰值_米']<=.5 and row['终点条件通过'] and not row['异常'] and row['时间_秒']<=300))
    for j in range(3):
        row[f'机{j+1}可用上限_牛']=actual[j]
        row[f'机{j+1}请求余量_牛']=margin[:,j].min()
        row[f'机{j+1}实际余量_牛']=(actual[j]-delivered[:,j]).min()
    a=matrix(folder,'推力余量优化')
    n=len(cmd)
    q=a[:n,1:4]
    shift=a[:n,7:10]
    cap=nominal*(1.-cfg['未知扰动控制']['余量控制']['预留比例'])
    ok['优化输出下发']=len(a)-n==row['未执行的末帧数'] and close(a[:n,0],act[:,0]-2.) and close(a[:n,4:7],cmd) and close(q+shift,cmd)
    ok['控制预留达标']=np.all(cmd<=cap+TOL) and np.all(cmd>=0)
    moved=(q>cap+TOL).any(axis=1)
    ok['分配方向']=np.all(shift[q<=cap+TOL]>=-TOL) and np.all(abs(shift[~moved])<=TOL)
    row.update(优化帧数=int(moved.sum()),协同增推帧数=int((shift>TOL).any(axis=1).sum()),
        单机最大转入_牛=shift.max(),单机最大让出_牛=-shift.min(),竖直支撑最大损失_牛=-a[:n,10].min(),
        优化前同状态名义余量_牛=(nominal-q).min())
    log,status=mixed(folder,'未知扰动反馈',[9])
    health,reasons=mixed(folder,'测力闭环诊断',[1,2,3])
    d=round(max(sensor['时延_秒'],cfg['通信时延_秒'])*100)
    ok['时延同步']=close(log[d:,0]+2-log[d:,1],d*.01) and np.all(log[d:,2]<=log[d:,0]+2+TOL)
    for kind,key in [('丢包','丢包区间'),('通道失效','失效区间')]:
        expected=np.zeros_like(reasons,dtype=bool)
        for i,left,right in sensor.get(key,[]):
            expected[:,i-1]=(log[:,1]>=left)&(log[:,1]<right)
        ok[kind+'时段逐绳复算']=np.array_equal(reasons==kind,expected)
    invalid=(status[:,0]=='测力无效')
    row['测力无效帧数']=int(invalid.sum())
    ok['失效不累积']=np.all(health[invalid,4]==0) and np.all(log[invalid,6:9].sum(axis=1)<3)
    if invalid.any():
        after=(log[:,0]>log[invalid,0][-1])&(status[:,0]=='有效')
        row['无效开始任务秒']=log[invalid,0][0]
        row['恢复估计任务秒']=log[after,0][0] if after.any() else None
    if name in SENSORS or name=='开发1':
        from week2_report import audit as cell_audit
        sensor_report,*_=cell_audit(folder)
        ok['传感链复算']=sensor_report['复算通过']
        ok['传感链不符项']=sensor_report['不符项'] or '无'
        row.update({k:sensor_report[k] for k in ('异常通道帧','张力复算最大差_牛','方向RMSE_度','张力RMSE_牛')})
    ok['复核不符项']='、'.join(k for k,v in ok.items() if k not in ('复核通过','复核不符项','工况') and not v)
    ok['复核通过']=not ok['复核不符项']
    row['复核通过']=ok['复核通过']
    row['通过']=bool(row['通过'] and ok['复核通过'] and row['位置达标且完成'] and not (clips|torqueclips).any())
    return row,ok


def compare(out,by_name):
    with (OUT.parent/'三四周抗扰_20261214/全航程验收.csv').open(encoding='utf-8-sig') as f:
        old={r['工况']:r for r in csv.DictReader(f)}
    pairs=[]
    for name,i in DEV.items():
        if name not in by_name:
            continue
        v=by_name[name]
        ref=old['复验'+str(i+1)]
        assert v['测量种子']==int(ref['测量种子']) and v['阵风种子']==int(ref['阵风种子'])
        z=dict(测量种子=v['测量种子'],阵风种子=v['阵风种子'])
        for key in ['位置峰值_米','位置RMSE_米','绳向误差峰值_度','时间_秒','张力下限_牛','已下发力矩最大利用率','最小推力余量_牛']:
            a=float(ref[key])
            b=v['名义最小请求余量_牛' if key=='最小推力余量_牛' else key]
            z['E8'+key],z['E9'+key],z['变化'+key]=a,b,b-a
        for label,item in [('E8',ref),('E9',v)]:
            x=matrix(ROOT.parent/item['原始记录'],'执行器请求与实际',range(4))
            z[label+'任一机超过名义95%帧数']=int((x[:,1:]>.95*931.95).any(axis=1).sum())
        pairs.append(z)
    if pairs:
        save(out/'开发配对.csv',pairs)


def charts(out,by_name):
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','Noto Sans CJK SC','DejaVu Sans'],
       'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,'font.size':10})
    red,green,blue,gray='#ac3928','#067461','#255296','#516377'
    fig,axes=plt.subplots(2,2,figsize=(13,8),layout='constrained')
    for ax,keys,title in zip(axes.ravel(),[DEV,UNSEEN,POWER,SENSORS],
            ('开发风廊','未参与调参的阵风','单机剩余推力上限（%）','测力异常')):
        rows=[by_name[k] for k in keys]
        labels=[str(r['阵风种子']) if keys in (DEV,UNSEEN) else r['工况'].replace('第','').replace('机','号·') for r in rows]
        bars=ax.bar(labels,[r['位置峰值_米'] for r in rows],width=.65,
                   color=[green if r['通过'] else red for r in rows])
        ax.axhline(.5,color=gray,ls='--',lw=1)
        ax.bar_label(bars,fmt='%.3f',padding=3,fontsize=9)
        ax.set(title=title,ylabel='载荷位置峰值误差（米）')
        ax.set_ylim(0,max(.63,max(r['位置峰值_米'] for r in rows)*1.24))
        ax.grid(axis='y',alpha=.14)
    fig.suptitle('三机吊运  |  绿色为整体验收通过，红色含裁剪、超限或中止。虚线为 0.5 米',size=15)
    fig.savefig(out/'风场与故障验证.png',dpi=160)
    plt.close(fig)
    fig,axs=plt.subplots(2,2,figsize=(12,7),layout='constrained')
    for i,ax in enumerate(axs.ravel()):
        f=ROOT.parent/by_name['开发'+str(i+1)]['原始记录']
        for folder,color,tag in [(next((E8/('复验'+str(i+1))).glob('第0001次*')),gray,'E8'),
                                 (f,green,'E9')]:
            x=matrix(folder,'执行器请求与实际',range(4))
            ax.plot(x[:,0]-2.,931.95-x[:,1:].max(axis=1),lw=1.,color=color,label=tag)
        ax.axhline(.055*931.95,color=blue,ls='--',lw=1,label='预留 5.5%')
        ax.set_xlim(123.,140.)
        ax.set_ylim(0,180)
        ax.set(title='阵风种子 '+str(7241+i),xlabel='任务时间（秒）',ylabel='最小请求余量（牛）')
        ax.grid(alpha=.15)
    axs[0,0].legend(ncol=3,loc='lower right',fontsize=8)
    fig.suptitle('开发风廊  |  局部放大 123–140 秒，名义上限减三架飞机中最大的推力请求',size=14)
    fig.savefig(out/'四组推力余量.png',dpi=160)
    plt.close(fig)


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--latest',action='store_true',help='复算各工况末次试验，另存')
    cli.add_argument('--partial',action='store_true',help='仅供进行中检查')
    args=cli.parse_args()
    out=OUT/('最近复算' if args.latest else '进行中') if args.partial or args.latest else OUT
    out.mkdir(exist_ok=True,parents=True)
    frozen=read(OUT,'试验前冻结')['SHA256']
    changed=[k for k,v in frozen.items() if digest(ROOT/k)!=v]
    if changed:
        raise RuntimeError('与冻结代码不符 '+str(changed))
    results={}
    checks=[]
    links=['# E9 原始记录及回放','']
    for name in CASES:
        runs=sorted((BASE/name).glob('第*次*'))
        f=runs[-1 if args.latest else 0] if runs else None
        if not f or not (f/'阶段统一验收.json').exists():
            if args.partial:
                continue
            raise RuntimeError('缺少验收文件 '+name)
        row,ok=audit(name,f)
        results[name]=row
        checks.append(ok)
        print(name,row['通过'],round(row['位置峰值_米'],4),round(row['可用最小请求余量_牛'],2),
            row['硬裁剪周期数'],row['失败项'],row['异常'],ok['复核不符项'],flush=True)
        import os
        rel=Path(os.path.relpath(f,out)).as_posix()
        links.append(f"- {name}　[原始数据](<{rel}/>)　[回放](<{rel}/山地运输回放.html>)　[验收](<{rel}/阶段统一验收.json>)")
    if not results:
        return 1
    save(out/'逐项复核.csv',checks)
    save(out/'全航程验收.csv',list(results.values()))
    (out/'原始数据与回放.md').write_text('\n'.join(links)+'\n',encoding='utf8')
    compare(out,results)
    if len(results)==len(CASES):
        charts(out,results)
        groups={'开发风廊':DEV,'留出风廊':UNSEEN}
        stats={key:statistics([results[k] for k in group]) for key,group in groups.items()}
        (out/'风廊统计.json').write_text(json.dumps(stats,ensure_ascii=False,indent=2),encoding='utf8')
    return 0 if all(o['复核通过'] for o in checks) else 1


if __name__=='__main__':
    raise SystemExit(main())
