"""Compare only complete, configuration-matched flights; retain failed history."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import csv,json,hashlib
from pathlib import Path
import numpy as np
from literature_basis import BASE


def load(path):return json.loads(path.read_text(encoding='utf-8'))


def summarize():
    root=group_path(BASE.parent/'数据','耦合NMPC验证_20261106');baseroot=group_path(BASE.parent/'数据','约束分配验证_20261106')
    latest={};history=[]
    for f in sorted(root.glob('第*次_*')):
        if not (f/'结果摘要.json').exists():continue
        r=load(f/'结果摘要.json');c=load(f/'初始参数与来源.json')
        history.append({'目录':f.name,'条件':r.get('条件'),'样本数':r.get('样本数'),'异常':r.get('异常')})
        settings=c.get('NMPC设置') or {}
        if settings.get('Hessian')=='精确Lagrangian Hessian' and settings.get('预测步_秒')==.2:
            latest[c['非理想条件']]=f
    pairs=[]
    for condition,folder in latest.items():
        r=load(folder/'结果摘要.json');c=load(folder/'初始参数与来源.json')
        candidates=[f for f in baseroot.glob('第*次_*') if (f/'初始参数与来源.json').exists() and
            load(f/'初始参数与来源.json').get('控制器')=='integral_filtered' and
            load(f/'初始参数与来源.json').get('非理想条件')==condition]
        if not candidates:raise ValueError('没有匹配基线')
        baseline=sorted(candidates)[-1];bc=load(baseline/'初始参数与来源.json')
        for key in ['随机种子','物理积分步_秒','控制周期_秒','任务','配置文件快照','真实载荷质量_千克','控制器估计载荷质量_千克','上游源码SHA256']:
            if c[key]!=bc[key]:raise ValueError('基线不公平：'+key)
        for method,f in [('积分几何基线',baseline),('耦合NMPC',folder)]:
            result=load(f/'结果摘要.json');e=load(f/'分层误差分析.json') if (f/'分层误差分析.json').exists() else {}
            pairs.append({'条件':condition,'方法':method,'目录':str(f),'异常':result.get('异常') or '',
                '位置加权RMSE_毫米':1000*e.get('全程位置',{}).get('时间加权RMSE_米',result.get('位置RMSE_米',float('nan'))),
                '载荷倾角峰值_度':result.get('载荷倾角峰值_度'),
                '总推力裁剪次数':result.get('总推力裁剪次数'),
                '求解耗时中位数_秒':e.get('耦合NMPC',{}).get('全部求解CPU中位数_秒'),
                '原始CSV_SHA256':hashlib.sha256((f/'中文采样数据.csv').read_bytes()).hexdigest()})
    (root/'全部阶段状态索引.json').write_text(json.dumps(history,ensure_ascii=False,indent=2),encoding='utf-8')
    if not pairs:return []
    with (root/'匹配配置对照.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(pairs[0]));writer.writeheader();writer.writerows(pairs)
    lines=['# 耦合NMPC实际对照','',
        '基线复用2026-11-06已有真实积分试验；逐项核对种子、任务、模型参数快照、对象/估计质量、积分/控制步和上游源码哈希一致。复用数据不冒充重新运行。每种非理想工况仅种子1，不证明普适性。','',
        '|条件|方法|加权位置RMSE（毫米）|倾角峰值（度）|总推力裁剪次数|异常|','|---|---|---:|---:|---:|---|']
    for r in pairs:lines.append('|%s|%s|%.4f|%.4f|%s|%s|'%(r['条件'],r['方法'],r['位置加权RMSE_毫米'],r['载荷倾角峰值_度'],r['总推力裁剪次数'],r['异常'] or '无'))
    lines+=['','失败案例只统计停止前前缀，不与完整基线直接作优劣结论。精确曲率、5Hz、0.2s×5步为当前候选；先前调试/曲率近似版本保留在阶段索引中。',
        'NMPC优化的是世界合力，保留原几何姿态内环；预测忽略机体姿态瞬态。没有逐电机安全、松绳恢复、连续碰撞或真机认证。']
    (root/'对照结果与解释.md').write_text('\n'.join(lines),encoding='utf-8')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    fonts={f.name for f in font_manager.fontManager.ttflist};plt.rcParams['font.sans-serif']=[f for f in ['Microsoft YaHei','Noto Sans CJK SC','DejaVu Sans'] if f in fonts]
    good=[r for r in pairs if not r['异常']]
    conditions=[s for s in ['ideal','mass_bias','local_imu_delay'] if len([r for r in good if r['条件']==s])==2]
    if conditions:
        fig,ax=plt.subplots(figsize=(10,5));x=np.arange(len(conditions))
        for i,method in enumerate(['积分几何基线','耦合NMPC']):
            values=[next(r['位置加权RMSE_毫米'] for r in good if r['条件']==s and r['方法']==method) for s in conditions]
            ax.bar(x+(i-.5)*.35,values,.35,label=method)
        labels={'ideal':'理想','mass_bias':'质量惯量+15%','local_imu_delay':'噪声+局部IMU/40ms延迟'}
        ax.set_xticks(x);ax.set_xticklabels([labels[s] for s in conditions]);ax.set_ylabel('完整任务位置加权RMSE（毫米）');ax.set_title('配置匹配对照，仅单种子探索实验');ax.legend();fig.tight_layout();fig.savefig(root/'匹配配置误差对照.png',dpi=160);plt.close(fig)
    return pairs


if __name__=='__main__':print(json.dumps(summarize(),ensure_ascii=False,indent=2))
