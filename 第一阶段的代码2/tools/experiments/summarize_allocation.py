"""Summarize completed real runs without rewriting their source records."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import csv,json
from pathlib import Path
import numpy as np


def summarize(root):
    root=Path(root);records=[]
    for folder in sorted(root.glob('第*次_*')):
        result=folder/'结果摘要.json'
        if not result.exists():continue
        r=json.loads(result.read_text(encoding='utf-8'))
        c=json.loads((folder/'初始参数与来源.json').read_text(encoding='utf-8'))
        error=folder/'分层误差分析.json';e=json.loads(error.read_text(encoding='utf-8')) if error.exists() else {}
        a=e.get('约束分配',{})
        records.append({'目录':folder.name,'控制器':r['控制器'],'条件':r['条件'],'种子':r['seed'],
            '名义预算比例':(c.get('约束分配设置') or {}).get('budget_ratio','不适用'),
            '异常':r['异常'] or '',
            '位置RMSE_毫米':1000*e.get('全程位置',{}).get('时间加权RMSE_米',r.get('位置RMSE_米',float('nan'))),
            '最大位置误差_毫米':1000*r.get('最大位置误差_米',float('nan')),
            '总推力裁剪次数':r.get('总推力裁剪次数'),
            '解析样本数':a.get('模式采样数',{}).get('0'),
            '精确QP样本数':a.get('模式采样数',{}).get('1'),
            '软QP样本数':a.get('模式采样数',{}).get('2'),
            '虚拟合力残差峰值_牛':a.get('虚拟合力残差峰值_牛'),
            '虚拟力矩残差峰值_牛米':a.get('虚拟力矩残差峰值_牛米'),
            '后级请求推力最大利用率':a.get('后级请求推力最大利用率'),
            '分配CPU最大_毫秒':a.get('分配CPU最大_毫秒')})
    if not records:raise ValueError('没有已记录的实验')
    with (root/'真实实验汇总.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]));w.writeheader();w.writerows(records)
    text=['# 约束分配实际运行结果','',
        '本批一圈八字、种子1；每个噪声工况仅一对探索性试验，不能据此证明普适性或统计显著性。质量失配仅对象质量/惯量增15%，估计值保持原值。0.86仅收紧名义预算，不改物理推力上限。','',
        '|控制器|条件|名义预算|加权RMSE（毫米）|总推力裁剪次数|异常|','|---|---|---|---:|---:|---|']
    for r in records:text.append('|%s|%s|%s|%.5f|%s|%s|'%(r['控制器'],r['条件'],r['名义预算比例'],r['位置RMSE_毫米'],r['总推力裁剪次数'],r['异常'] or '无'))
    text+=['','## 配对原始状态差异','']
    for condition in ['ideal','mass_bias','local_imu_delay']:
        pair=[r for r in records if r['条件']==condition and (r['控制器']=='integral_filtered' or r['名义预算比例']==.95)]
        if len(pair)!=2:continue
        arrays=[]
        for r in pair:
            with (root/r['目录']/'中文采样数据.csv').open(encoding='utf-8-sig',newline='') as f:
                rows=list(csv.reader(f));arrays.append(np.asarray(rows[1:],float))
        if arrays[0].shape==arrays[1].shape:
            text.append('- %s：相同采样表全部数值的最大绝对差 %.9g（混合字段各自原单位，不作为单一物理误差指标）。'%(condition,float(abs(arrays[0]-arrays[1]).max())))
    text+=['','失败实验的RMSE只覆盖停止前的前缀，不与完整任务RMSE直接比较。约束未激活时不应宣称跟踪提升。软QP残差不是实测拉力；无松绳恢复、逐电机混控或严格实时保证。所有失败记录保留。','',
        '各目录：中文采样数据.csv、逐机完整状态与控制数据.csv、逐机状态/控制曲线、分层误差图；新候选另有分配可行性.csv和约束分配诊断图。']
    (root/'实验汇总与边界.md').write_text('\n'.join(text),encoding='utf-8')
    return records


if __name__=='__main__':
    import sys
    print(json.dumps(summarize(sys.argv[1]),ensure_ascii=False,indent=2))
