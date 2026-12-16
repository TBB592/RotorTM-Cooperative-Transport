"""E9, four tuning pairs, six held-out development pairs and single-factor tests."""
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

KIND='五六周动力余量_20261214'
DEV={'开发'+str(i+1):i for i in range(4)}
UNSEEN={'留出'+str(i-3):i for i in range(4,10)}
SENSORS={
    '测力噪声':{'噪声_牛':2.},
    '测力偏置':{'偏置_牛':[5.,0.,0.]},
    '测力延迟':{'时延_秒':.12},
    '三绳丢包':{'丢包区间':[[i,126.,126.2] for i in (1,2,3)]},
    '二绳失效':{'失效区间':[[2,127.,129.]]},
}
POWER={f'第{i}机{p}':(i,p/100.) for p in (95,90,85) for i in (1,2,3)}
CASES={**DEV,**UNSEEN,'无风':0,**dict.fromkeys(SENSORS,0),**dict.fromkeys(POWER,0)}


def spec(name):
    index=CASES[name]
    single,power=POWER.get(name,(0,1.))
    config=configuration('静风' if name=='无风' else '风廊','E',version=3,power=power,single=single)
    config['标量测力'].update(SENSORS.get(name,{}))
    params=json.loads((ROOT/'参数设置/五六周余量候选.json').read_text(encoding='utf8'))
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
