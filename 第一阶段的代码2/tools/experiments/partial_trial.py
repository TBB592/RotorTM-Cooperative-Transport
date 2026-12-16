"""Explicit E11 candidate, same blind parameters and plant as E10."""
import json
from pathlib import Path
import sys
if sys.platform=='win32' and __name__=='__main__':
    from local_offline import install
    install()
from margin_trials import ROOT,spec as base
KIND='单绳容错_20261215'
OUT=ROOT.parent/'报告'/KIND
DATA=ROOT.parent/'数据/05_其他实验'/KIND
groups=json.loads((OUT/'分组.json').read_text(encoding='utf8'))

def spec(index):
    r=groups[index]
    job=base('开发1')
    job.seed,job.wind_seed=r['种子']
    job.output_kind=KIND+'/'+r['名称']
    job.case_config['未知扰动控制'].update(版本=11,平衡分配=[.8,.28,50.,.8],单绳容错={'正交残差上限_牛米':12.})
    job.case_config['标量测力'].update(失效区间=[[i,r['起点'],r['起点']+2.] for i in r['通道']],时延_秒=r.get('延迟',.04))
    return job

if __name__=='__main__':
    from synchronous_transport import run
    i=int(sys.argv[1])
    if not 0<=i<len(groups):
        raise IndexError(i)
    if list((DATA/groups[i]['名称']).glob('第*')):
        raise FileExistsError('保留已有试验，请用独立的复现实验目录')
    folder,result=run(spec(i))
    print('FINISHED',groups[i]['名称'],result.get('最大位置误差_米'),result.get('异常'),result.get('统一验收通过'),flush=True)
    raise SystemExit(0 if result.get('统一验收通过') else 1)
