"""Read actual records, export plots, and assess predeclared terminal criteria."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import json,csv,hashlib
from pathlib import Path
import numpy as np
from literature_basis import BASE
from upstream_analysis import analyze

def summarize():
    records=[]
    for kind in ['箱体工程验证_20261109','箱体步长检查_20261109']:
        for folder in sorted(group_path(BASE.parent/'数据',kind).glob('第*次_*')):
            if not (folder/'结果摘要.json').exists():continue
            source=folder/'中文采样数据.csv';digest=hashlib.sha256(source.read_bytes()).hexdigest()
            analyze(folder)
            with source.open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
            def col(k):return np.array([float(z[k]) for z in rows])
            t=col('任务时间_秒');p=np.column_stack([col('载荷实际'+a+'_米')-col('载荷参考'+a+'_米') for a in 'XYZ'])
            v=np.column_stack([col('载荷实际速度'+a+'_米每秒') for a in 'XYZ'])
            q=np.column_stack([col('载荷四元数'+a+'_无量纲') for a in ['qw','qx','qy','qz']]);q=q/np.linalg.norm(q,axis=1)[:,None]
            angle=np.degrees(2*np.arccos(np.clip(abs(q[:,0]),0,1)))
            final=t>=t[-1]-3
            terminal={'门槛来源':'已批准方案；位置0.10m，完整姿态误差5度，速度0.05m/s，连续3秒',
                      '末3秒最大位置误差_米':float(np.linalg.norm(p[final],axis=1).max()),
                      '末3秒最大姿态误差_度':float(angle[final].max()),
                      '末3秒最大速度_米每秒':float(np.linalg.norm(v[final],axis=1).max())}
            terminal['终点保持数值条件通过']=bool(terminal['末3秒最大位置误差_米']<=.1 and terminal['末3秒最大姿态误差_度']<=5 and terminal['末3秒最大速度_米每秒']<=.05)
            meta=json.loads((folder/'原生物理推进记录.json').read_text(encoding='utf-8'))
            count=sum(e['类型']=='松紧事件' for e in meta['事件'])
            terminal.update(松紧几何事件数=count,重张紧冲击数=sum(e['类型']=='重张紧冲击' for e in meta['事件']),
                            整体基线验收状态='未完成验收',尚未通过原因='原生几何事件高频，数值收敛及完整几何未通过，不以位置小误差认定物理可靠')
            (folder/'终点验收与物理边界.json').write_text(json.dumps(terminal,ensure_ascii=False,indent=2),encoding='utf-8')
            (folder/'本次结论.md').write_text('# 本次真实数据结论\n\n'+json.dumps(terminal,ensure_ascii=False,indent=2)+'\n\n图表解读.md解释各图，原生物理推进记录.json保存全部事件；不能把事件数称为真实绳子松弛次数。无人机参数仍含代理，未认证实物能力。',encoding='utf-8')
            assert hashlib.sha256(source.read_bytes()).hexdigest()==digest
            records.append({'目录':str(folder),'CSV_SHA256':digest,'结果':json.loads((folder/'结果摘要.json').read_text(encoding='utf-8')),'验收':terminal,'图片数':len(list(folder.glob('*.png')))})
    (group_path(BASE.parent/'数据','箱体工程验证_20261109/实际实验索引.json')).write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(records,ensure_ascii=False,indent=2))

if __name__=='__main__':summarize()
