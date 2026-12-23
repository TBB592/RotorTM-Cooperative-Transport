"""Week 5/6 controls on one fixed clock. Offline RotorTM, development seeds only."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys
from unittest.mock import patch

if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()

from margin_trials import ROOT, spec as base
KIND='五六周分配与测力复核_20261222'
DATA=ROOT.parent/'数据/05_其他实验'/KIND
OUT=ROOT.parent/'报告'/KIND
SEEDS=tuple(range(7241,7251))
MODES=('C','D','D14')
PERIOD=251.


def spec(seed,mode,drop=False,batch='首批'):
    """C = disturbance compensation. D = + E10 allocation. D14 = D + E14 sensing."""
    if seed not in SEEDS or mode not in MODES or not batch.isalnum():
        raise ValueError('检查开发种子、组名和批次')
    path=ROOT.parent/'报告/协同抗扰_20261215/全部试验.csv'
    with path.open(encoding='utf-8-sig') as f:
        row,=[r for r in csv.DictReader(f) if r['组别']=='开发验证' and int(r['阵风种子'])==seed]
    source=ROOT.parent/row['原始记录']/'初始参数与来源.json'
    old=json.loads(source.read_text(encoding='utf-8-sig'))
    job=base('开发1')
    job.seed=int(row['测量种子'])
    job.wind_seed=seed
    cfg=job.case_config=old['研究实验配置']
    b=cfg['未知扰动控制']
    if (b['版本']!=10 or b['组']!='E' or cfg['执行器']['可用推力比例']!=[1.,1.,1.]
            or cfg['标量测力']['噪声_牛']!=.5 or cfg['标量测力']['失效区间']
            or old['随机种子']!=job.seed or job.seed!=seed-1141):
        raise ValueError('配置与正常动力 E10 记录不一致')
    b.update(组='C' if mode=='C' else 'D',参考秒=PERIOD)
    # The governor can write to goal even for group D. Remove both writers.
    for key in ('协同调速','爬升参考限速','单绳容错'):
        b.pop(key,None)
    if mode=='C':
        for key in ('余量控制','平衡分配','差动阻尼'):
            b.pop(key,None)
    if mode=='D14':
        b.update(版本=14,单绳容错={'正交残差上限_牛米':12.,'角动量样本数':21})
    if drop:
        # Physics clock, never provided to the observer. One scalar channel only.
        cfg['标量测力']['失效区间']=[[2,145.,147.]]
    fault='二绳缺测' if drop else '正常测力'
    job.output_kind=f'{KIND}/{batch}/{seed}_{mode}_{fault}'
    return job,source


def run_one(seed,mode,drop=False,batch='首批'):
    import synchronous_transport,blind_transport,equilibrium,reserve_tracking
    import partial_tension,window_tension,matched_tension,independent_tension
    job,source=spec(seed,mode,drop,batch)
    dest=ROOT.parent/'数据/05_其他实验'/job.output_kind
    dest.mkdir(exist_ok=False,parents=True)
    files=[Path(m.__file__) for m in (synchronous_transport,blind_transport,equilibrium,
        reserve_tracking,partial_tension,window_tension,matched_tension,independent_tension)]
    files.append(Path(__file__))
    snapshot=dest/'试验代码'
    snapshot.mkdir()
    meta=dict(分组=mode,测力异常=drop,风场种子=seed,测量种子=job.seed,
              参数来源=source.relative_to(ROOT.parent).as_posix(),
              来源摘要=hashlib.sha256(source.read_bytes()).hexdigest(),配置=job.case_config,代码={})
    for file in files:
        data=file.read_bytes()
        (snapshot/file.name).write_bytes(data)
        meta['代码'][file.name]=hashlib.sha256(data).hexdigest()
    (dest/'运行配置.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf8')
    if mode=='D14':
        # Local process only. The frozen simulator still selects the original D route.
        with patch.object(partial_tension,'PartialObserver',independent_tension.ImpulseObserver), \
             patch.object(partial_tension,'PartialTeam',independent_tension.ImpulseTeam):
            folder,result=synchronous_transport.run(job)
    else:
        folder,result=synchronous_transport.run(job)
    print('完成',folder,result.get('最大位置误差_米'),result.get('异常'),flush=True)


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('seed',type=int,choices=SEEDS)
    cli.add_argument('mode',choices=MODES)
    cli.add_argument('--drop',action='store_true')
    cli.add_argument('--batch',default='首批')
    args=cli.parse_args()
    run_one(args.seed,args.mode,args.drop,args.batch)
