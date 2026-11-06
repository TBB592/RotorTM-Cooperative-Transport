"""Recorded predictions vs independently integrated plant, with explicit timing."""
import csv,json
from pathlib import Path
import numpy as np


def read_csv(path):
    with path.open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
    return {k:np.asarray([float(r[k]) for r in rows]) for k in rows[0]} if rows else {}


def export_nmpc_report(folder):
    folder=Path(folder);path=folder/'NMPC预测与求解.csv'
    if not path.exists():return None
    d=read_csv(path);c=read_csv(folder/'中文采样数据.csv')
    if not d or not c:return None
    cfg=json.loads((folder/'初始参数与来源.json').read_text(encoding='utf-8'))
    h=cfg['NMPC设置']['预测步_秒'];t=d['任务时间_秒'];tc=c['任务时间_秒']
    keep=(t>=0)&(t+h<=tc[-1]+1e-8)
    predicted=np.column_stack([d['下一节点预测载荷位置'+a+'_米'] for a in 'XYZ'])[keep]
    actual=np.column_stack([np.interp(t[keep]+h,tc,c['载荷实际'+a+'_米']) for a in 'XYZ'])
    error=np.linalg.norm(predicted-actual,axis=1)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    fonts={f.name for f in font_manager.fontManager.ttflist}
    plt.rcParams['font.sans-serif']=[s for s in ['Microsoft YaHei','Noto Sans CJK SC','DejaVu Sans'] if s in fonts]
    plt.rcParams['axes.unicode_minus']=False
    fig,ax=plt.subplots(3,1,figsize=(11,10))
    ax[0].plot(t[keep],1000*error);ax[0].set_ylabel('毫米');ax[0].set_title('下一预测节点载荷位置与真实积分位置的差异（实际CSV按物理时间插值）')
    ax[1].semilogy(t,np.maximum(d['求解耗时_秒'],1e-9)*1000);ax[1].axhline(1000*h,color='r',linestyle='--');ax[1].set_ylabel('毫秒，对数轴');ax[1].set_title('含首次初始化的实际求解耗时；红线为%.1fHz规划周期，非姿态环周期'%(1/h))
    ax[2].plot(t,d['初节点最小预测拉力_牛']);ax[2].axhline(.05,color='r',linestyle='--');ax[2].set_ylabel('牛');ax[2].set_xlabel('物理任务时间（秒）');ax[2].set_title('预测初节点最小绳拉力；不是传感器实测拉力')
    fig.tight_layout();fig.savefig(folder/'NMPC预测与求解诊断.png',dpi=160);plt.close(fig)
    # Infer aircraft IDs from recorded fields, never assume a fixed CSV width.
    import re
    ids=sorted(int(re.fullmatch(r'无人机(\d+)期望世界合力X_牛',k)[1]) for k in d if re.fullmatch(r'无人机(\d+)期望世界合力X_牛',k))
    tracker=read_csv(folder/'NMPC各机轨迹跟踪.csv') if (folder/'NMPC各机轨迹跟踪.csv').exists() else {}
    fig,ax=plt.subplots(len(ids),1,figsize=(11,8),sharex=True);ax=np.atleast_1d(ax)
    for a,i in zip(ax,ids):
        desired=np.linalg.norm(np.column_stack([d['无人机%d期望世界合力%s_牛'%(i,k)] for k in 'XYZ']),axis=1)
        a.plot(t,desired,label='NMPC期望世界合力模');a.plot(tc,c['无人机%d推力指令_牛'%i],label='姿态内环后施加总推力指令')
        if tracker:
            corrected=np.linalg.norm(np.column_stack([tracker['无人机%d轨迹跟踪请求世界合力%s_牛'%(i,k)] for k in 'XYZ']),axis=1)
            a.plot(tracker['任务时间_秒'],corrected,':',label='轨迹跟踪修正后的世界合力模')
        a.set_ylabel('无人机%d（牛）'%i);a.legend()
    ax[0].set_title('理想方向预测与真实姿态执行的接口差异；均为指令，不是推力实测')
    ax[-1].set_xlabel('物理任务时间（秒）');fig.tight_layout();fig.savefig(folder/'NMPC各机期望合力与执行推力.png',dpi=160);plt.close(fig)
    report={'有效预测对齐数':int(keep.sum()),'下一预测节点位置差RMSE_米':float(np.sqrt(np.mean(error**2))) if len(error) else None,
        '统计范围':'本CSV记录的所有求解；离线含负时间预热，交互任务前等待另存目录',
        '本CSV求解次数':len(t),'全部求解CPU最大_秒':float(d['求解耗时_秒'].max()),
        '全部求解CPU中位数_秒':float(np.median(d['求解耗时_秒'])),
        '规划周期_秒':h,'超过规划周期次数':int(np.count_nonzero(d['求解耗时_秒']>h)),
        '约束原尺度最大越界_混合单位':float(d['最大约束越界'].max()),
        '初节点最小预测拉力_牛':float(d['初节点最小预测拉力_牛'].min()),
        '边界':'仅理想姿态内环预测；真实对象保留姿态动态。插值只用于读后对齐，不更改原始CSV。离线求解时冻结物理时间，不等于实时飞行。'}
    if tracker:
        tt=tracker['任务时间_秒'];valid=(tt>=tc[0])&(tt<=tc[-1]);tt=tt[valid]
        fig,axes=plt.subplots(2,1,figsize=(11,7),sharex=True);metrics={}
        for i in ids:
            values=[]
            for ax,group,unit in zip(axes,['位置','速度'],['米','米每秒']):
                actual=np.column_stack([np.interp(tt,tc,c['无人机%d%s%s_%s'%(i,group,k,unit)]) for k in 'XYZ'])
                ref=np.column_stack([tracker['无人机%dNMPC参考%s%s_%s'%(i,group,k,unit)][valid] for k in 'XYZ'])
                err=np.linalg.norm(actual-ref,axis=1);ax.plot(tt,err,label='无人机%d'%i)
                values.append(float(np.sqrt(np.mean(err**2))))
            metrics[str(i)]={'位置样本RMSE_米':values[0],'速度样本RMSE_米每秒':values[1]}
        axes[0].set_ylabel('米');axes[0].set_title('各机真实积分位置相对本次NMPC规划/插值参考；不是载荷误差')
        axes[1].set_ylabel('米/秒');axes[1].set_xlabel('物理任务时间（秒）')
        for ax in axes:ax.legend()
        fig.tight_layout();fig.savefig(folder/'NMPC各机轨迹跟踪误差.png',dpi=160);plt.close(fig)
        report['各机相对规划轨迹的误差']=metrics
    (folder/'NMPC诊断摘要.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    (folder/'NMPC图表说明.md').write_text('# NMPC专用图\n\n预测与求解诊断：下一预测步的载荷位置相对真实积分的差异、实际求解CPU耗时及预测初节点最小拉力。耗时采用对数轴并包含预热首次求解；不能宣称达到实时。\n\n各机期望合力与执行推力：期望三维世界合力模、轨迹跟踪修正后的世界合力模、当前真实姿态投影后施加的标量推力指令比较；均非实测推力。\n\n各机轨迹跟踪误差（有轨迹跟踪CSV时）：真实积分位置/速度减去NMPC计划经Hermite插值的参考，按真实任务时间对齐。不是载荷误差，也不是从实际轨迹反向补造的参考。\n\n误差分析03中的NMPC绳向参考是下一预测节点的绳向，不是固定平衡绳向。完整计划保存在NMPC完整预测计划.npz，维度为求解次数×状态/输入维度×预测节点。状态顺序见coupled_prediction.py。\n',encoding='utf-8')
    return report
