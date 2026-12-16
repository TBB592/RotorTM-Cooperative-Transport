"""Paired development seeds only. A failed route remains a failed route."""
from pathlib import Path
from types import SimpleNamespace
from multiprocessing import get_context
import argparse
import json
import sys
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
import project_paths
from blind_pairs import configuration,DEVELOPMENT

KIND='三四周抗扰_20261214'
CASES={label+str(i+1):(label,i) for label in ('联合','仅分配','仅调速') for i in (0,1)}
CASES['联合静风']=('联合静风',0)
CASES['联合3']=('联合',2)
CASES['联合4']=('联合',3)
CASES['分向1']=('分向',0)
CASES['分向2']=('分向',1)
FIRST=list(CASES)
for index in range(4):
    CASES['复验'+str(index+1)]=('联合',index)
CASES['复验静风']=('联合静风',0)


def spec(name):
    label,index=CASES[name]
    config=configuration('静风' if label=='联合静风' else '风廊','E',version=3)
    version='三四周余量控制.json' if name in FIRST else '三四周联合复验.json'
    params=json.loads((ROOT/'参数设置'/version).read_text(encoding='utf8'))
    if label in ('仅调速','分向'):
        params.pop('余量控制')
    if label in ('仅分配','分向'):
        params.pop('协同调速')
    config['未知扰动控制'].update(params)
    seed,wind=DEVELOPMENT[index]
    return SimpleNamespace(controller='spread_integral',mission='mountain',condition='local_imu_delay',
                           dt=.005,seed=seed,wind_seed=wind,output_kind=KIND+'/'+name,case_config=config)


def run_one(name):
    from synchronous_transport import run
    folder,result=run(spec(name))
    print('FINISHED',name,folder,result.get('最大位置误差_米'),result.get('异常'),flush=True)
    return result.get('统一验收通过',False)


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--workers',type=int,default=4)
    cli.add_argument('--cases',nargs='+',choices=CASES,default=list(CASES))
    args=cli.parse_args()
    if not 1<=args.workers<=12 or len(set(args.cases))!=len(args.cases):
        cli.error('进程数须在 1 至 12 之间，不能重复指定同一工况')
    import synchronous_transport
    with get_context('fork').Pool(args.workers) as pool:
        passed=pool.map(run_one,args.cases,chunksize=1)
    print('验收汇总',dict(zip(args.cases,passed)),flush=True)
    raise SystemExit(0 if all(passed) else 1)
