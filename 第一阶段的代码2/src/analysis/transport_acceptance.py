"""Predeclared report terminal criteria applied to saved simulation records."""
import csv,json,hashlib
from pathlib import Path
import numpy as np

def assess(folder,plots=False,render=True,publish=True):
    folder=Path(folder);source=folder/'中文采样数据.csv'
    digest=hashlib.sha256(source.read_bytes()).hexdigest()
    with source.open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
    def col(k):return np.array([float(z[k]) for z in rows])
    t=col('任务时间_秒');p=np.column_stack([col('载荷实际'+a+'_米')-col('载荷参考'+a+'_米') for a in 'XYZ'])
    v=np.column_stack([col('载荷实际速度'+a+'_米每秒') for a in 'XYZ'])
    q=np.column_stack([col('载荷四元数'+a+'_无量纲') for a in ['qw','qx','qy','qz']]);qn=np.linalg.norm(q,axis=1);q=np.divide(q,qn[:,None],out=np.zeros_like(q),where=qn[:,None]>1e-12)
    angle=np.degrees(2*np.arccos(np.clip(abs(q[:,0]),0,1)))
    meta=json.loads((folder/'原生物理推进记录.json').read_text(encoding='utf-8'))
    result=json.loads((folder/'结果摘要.json').read_text(encoding='utf-8'))
    config=json.loads((folder/'初始参数与来源.json').read_text(encoding='utf-8'))
    cadence=float(config.get('记录采样周期_秒',.05));duration=float(config['任务']['总任务时间_秒'])
    if not np.isfinite(cadence) or cadence<=0:raise ValueError('记录采样周期必须为有限正数')
    finite=bool(len(t)>1 and np.all(np.isfinite(np.column_stack([t,p,v,q]))) and np.all(qn>1e-12))
    checks={'有限有效状态':finite,'时间严格递增':bool(len(t)>1 and np.all(np.diff(t)>0)),
            '无超限采样间隙':bool(len(t)>1 and np.max(np.diff(t))<=cadence*1.5+1e-8),
            '覆盖任务起点':bool(len(t)>0 and abs(t[0])<=cadence+1e-8),
            '覆盖任务终点':bool(len(t)>0 and t[-1]>=duration-cadence-1e-8),
            '至少记录连续三秒':bool(len(t)>1 and t[-1]-t[0]>=3.-1e-8)}
    integrity=all(checks.values());complete=bool(not result.get('异常') and integrity)
    mask=t>=t[-1]-3 if len(t) else np.zeros(0,dtype=bool)
    values=[float(np.linalg.norm(p[mask],axis=1).max()),float(angle[mask].max()),float(np.linalg.norm(v[mask],axis=1).max())] if mask.any() else [None,None,None]
    record={'验收版本':2,'记录完整性检查':checks,'记录完整性通过':integrity,'终点门槛':{'连续保持_秒':3.,'位置误差_米':.1,'完整姿态误差_度':5.,'速度_米每秒':.05},
            '记录覆盖完整任务':complete,'末3秒最大位置误差_米':values[0],'末3秒最大完整姿态误差_度':values[1],'末3秒最大速度_米每秒':values[2],
            '终点条件通过':bool(complete and values[0]<=.1 and values[1]<=5 and values[2]<=.05),
            '原生几何事件数':sum(z['类型']=='松紧事件' for z in meta['事件']),
            '原始CSV_SHA256':digest,'解释':'终点条件不是完整安全认证；未包含真实桨盘碰撞、单桨动态或真机可用性'}
    (folder/'运输验收.json').write_text(json.dumps(record,ensure_ascii=False,indent=2),encoding='utf-8')
    if plots:
        from upstream_analysis import analyze
        analyze(folder)
        import matplotlib;matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,axes=plt.subplots(2,1,figsize=(10,6),sharex=True)
        axes[0].plot(t,angle,label='完整姿态误差');axes[0].plot(t,col('载荷倾角_度'),label='仅倾角');axes[0].set_ylabel('角度（度）');axes[0].legend()
        axes[1].plot(t,np.linalg.norm(v,axis=1),label='实际速度');axes[1].set(xlabel='任务时间（秒）',ylabel='速度（米/秒）');axes[1].legend()
        fig.tight_layout();fig.savefig(folder/'18_完整姿态与终点速度.png',dpi=140);plt.close(fig)
    (folder/'运输验收说明.md').write_text('# 运输验收\n\n```json\n'+json.dumps(record,ensure_ascii=False,indent=2)+'\n```\n\n18号图分别看完整姿态与速度，倾角小不等于航向保持；全部图含义见图表解读.md。',encoding='utf-8')
    assert hashlib.sha256(source.read_bytes()).hexdigest()==digest
    if render and not plots and rows:
        from core_charts import render_core
        render_core(folder)
    if publish:
        from simple_results import publish_safely
        publish_safely(folder)
    return record
