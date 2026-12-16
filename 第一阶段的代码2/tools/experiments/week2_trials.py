"""Development set only, preserving the upstream simulator and historical defaults."""
from pathlib import Path
import sys
from types import SimpleNamespace
import argparse
from multiprocessing import get_context
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
import project_paths
from blind_pairs import configuration,DEVELOPMENT

# Failure intervals use the sensor clock, including the 2 s preflight hold.
TRIALS={
    '标量静风':('静风','E',3,0,{}),
    '三维静风':('静风','G',3,0,{}),
    '标量风廊':('风廊','E',3,0,{}),
    '三维复核':('风廊','G',3,1,{}),
    '测力噪声':('风廊','E',3,0,{'噪声_牛':2.}),
    '单绳偏置':('风廊','E',3,0,{'偏置_牛':[5.,0.,0.]}),
    '测力延迟':('风廊','E',3,0,{'时延_秒':.12}),
    '短时丢包':('风廊','E',3,0,{'丢包区间':[[i,126.,126.2] for i in (1,2,3)]}),
    '单绳失效':('风廊','E',3,0,{'失效区间':[[2,127.,129.]]}),
    '回归静风':('静风','E',5,0,{}),
    '回归风廊':('风廊','E',5,0,{}),
    '回归复核':('风廊','E',5,1,{}),
    '标量复核':('风廊','E',3,1,{}),
    '三维风廊':('风廊','G',3,0,{}),
    '纯回归静风':('静风','E',6,0,{}),
    '纯回归风廊':('风廊','E',6,0,{}),
    '纯回归复核':('风廊','E',6,1,{}),
}
# The first two injected runs are retained in the archive for the filter ablation.
for label in ('短时丢包','单绳失效'):
    TRIALS['退出复验'+label]=TRIALS[label]
    case,group,_,i,fault=TRIALS[label]
    TRIALS['回归'+label]=(case,group,5,i,fault)
KIND='第二周测力_20261214'
# The old unguarded trajectories remain available to the offline report only.
CURRENT=[name for name in TRIALS if name not in ('短时丢包','单绳失效')]


def spec(name):
    case,group,v,i,fault=TRIALS[name]
    settings=configuration(case,group,version=v)
    settings['标量测力'].update(fault)
    seed,wind=DEVELOPMENT[i]
    return SimpleNamespace(controller='spread_integral',mission='mountain',condition='local_imu_delay',
                           dt=.005,seed=seed,wind_seed=wind,output_kind=KIND+'/'+name,case_config=settings)


def run_one(name):
    from synchronous_transport import run
    folder,data=run(spec(name))
    print('FINISHED',name,folder,data.get('最大位置误差_米'),data.get('异常'),flush=True)
    return data.get('统一验收通过',False)


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--workers',type=int,default=4)
    cli.add_argument('--cases',nargs='+',choices=CURRENT,default=CURRENT)
    args=cli.parse_args()
    if not 1<=args.workers<=12 or len(set(args.cases))!=len(args.cases):
        cli.error('进程数须在 1 至 12 之间，不能重复指定同一工况')
    import synchronous_transport
    with get_context('fork').Pool(args.workers) as pool:
        passed=pool.map(run_one,args.cases,chunksize=1)
    print('验收汇总',dict(zip(args.cases,passed)),flush=True)
    raise SystemExit(0 if all(passed) else 1)
