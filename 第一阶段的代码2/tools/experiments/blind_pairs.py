"""Development pairs only. No final-validation seed is consumed by this script."""
import argparse
import csv
import json
import sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from scipy.stats import beta

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
import project_paths
from blind_report import evaluate

DEVELOPMENT=[(6100+i,7241+i) for i in range(10)]


def configuration(case,group,window=.2,delay=.04,noise=.5,power=1.,single=0,duration=None,version=3):
    base=ROOT/'参数设置'
    if group=='B':
        old='静风同预瞄' if case=='误报' else case
        s=json.loads((base/('分部气动'+old+'.json')).read_text(encoding='utf8'))
    else:
        s=json.loads((base/('未知扰动'+case+'.json')).read_text(encoding='utf8'))
        ctrl=s['未知扰动控制']
        profiles=json.loads((base/'抗扰候选版本.json').read_text(encoding='utf8'))
        ctrl.update(profiles[str(version)])
        ctrl.update(组=group,观测窗_秒=window,版本=version)
        if group=='F':
            if duration is None:
                raise ValueError('E 未抵达终点，F 无可配对时长')
            ctrl['参考秒']=duration
        s['标量测力'].update(时延_秒=delay,噪声_牛=noise)
    s['通信时延_秒']=delay
    s['执行器']['可用推力比例']=[power if single in (0,i) else 1. for i in (1,2,3)]
    return s


def statistics(rows):
    n=len(rows)
    hits=sum(int(r['通过']) for r in rows)
    if not n:
        raise ValueError('空统计')
    low=0. if hits==0 else beta.ppf(.025,hits,n-hits+1)
    high=1. if hits==n else beta.ppf(.975,hits+1,n-hits)
    values=[r['位置峰值_米'] for r in rows if r.get('位置峰值_米') is not None]
    return dict(计划运行数=n,成功数=hits,成功率=hits/n,精确区间下限=low,精确区间上限=high,
                有记录组数=len(values),最大误差均值=float(np.mean(values)) if values else None,
                最大误差中位数=float(np.median(values)) if values else None,
                最大误差最差值=max(values) if values else None)


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--cases',nargs='+',choices=['静风','误报','风廊','强风'],default=['静风','误报'])
    cli.add_argument('--groups',default='E')
    cli.add_argument('--version',type=int,choices=[1,2,3,4,5,6],default=3)
    cli.add_argument('--seeds',type=int,choices=range(1,11),default=1)
    cli.add_argument('--window',type=float,choices=[.1,.2,.4],default=.2)
    cli.add_argument('--delay',type=float,choices=[0.,.04,.08,.12],default=.04)
    cli.add_argument('--noise',type=float,choices=[0.,.5,1.,2.],default=.5)
    cli.add_argument('--power',type=float,choices=[1.,.95,.90,.85],default=1.)
    cli.add_argument('--single',type=int,choices=[0,1,2,3],default=0)
    args=cli.parse_args()
    if not args.groups or set(args.groups)-set('ABCDEFG') or ('F' in args.groups and 'E' not in args.groups):
        cli.error('只允许 A 至 G 组，F 必须与 E 配对')
    from synchronous_transport import run
    from tempfile import mkdtemp
    parent=ROOT.parent/'报告/未知扰动三机_20261213'
    parent.mkdir(exist_ok=True,parents=True)
    out=Path(mkdtemp(prefix='开发配对_',dir=parent))
    print(out,flush=True)
    records=[]
    (out/'批次配置.json').write_text(json.dumps(vars(args),ensure_ascii=False,indent=2),encoding='utf8')
    for case in args.cases:
        for seed,wind_seed in DEVELOPMENT[:args.seeds]:
            duration=None
            for group in sorted(set(args.groups)):
                r=dict(工况=case,组=group,测量种子=seed,阵风种子=wind_seed,通过=False)
                records.append(r)
                try:
                    spec=configuration(case,group,args.window,args.delay,args.noise,args.power,args.single,duration,args.version)
                    name='未知扰动配对/'+case+'/'+group
                    task=SimpleNamespace(controller='spread_integral',mission='mountain',condition='local_imu_delay',
                              dt=.005,seed=seed,wind_seed=wind_seed,output_kind=name,case_config=spec)
                    folder,result=run(task)
                    r['记录']=str(folder.relative_to(ROOT.parent))
                    if result.get('异常') or not result.get('样本数'):
                        r['异常']=result.get('异常') or '无样本'
                    if result.get('样本数'):
                        if group=='E' and not result.get('异常'):
                            duration=json.loads((folder/'初始参数与来源.json').read_text(encoding='utf8'))['任务']['总任务时间_秒']
                        metrics,_=evaluate(folder)
                        r.update({k:v for k,v in metrics.items() if k!='工况'})
                except Exception as exc:
                    r['异常']=repr(exc)
                    print(r,flush=True)
                keys=list(dict.fromkeys(k for item in records for k in item))
                with (out/'全量记录.csv').open('w',newline='',encoding='utf-8-sig') as f:
                    writer=csv.DictWriter(f,fieldnames=keys)
                    writer.writeheader()
                    writer.writerows(records)
                stats={c+g:statistics([r for r in records if r['工况']==c and r['组']==g])
                       for c,g in sorted(set((r['工况'],r['组']) for r in records))}
                (out/'成功率及95区间.json').write_text(json.dumps(stats,ensure_ascii=False,indent=2),encoding='utf8')
    if {'静风','误报'}<=set(args.cases) and 'E' in args.groups:
        comparisons=[]
        for seed,_ in DEVELOPMENT[:args.seeds]:
            pair={r['工况']:r for r in records if r['测量种子']==seed and r['组']=='E'}
            match=all(pair['误报'].get(k) and pair['误报'][k]==pair['静风'].get(k)
                      for k in ('请求与执行SHA256','状态与参考SHA256'))
            comparisons.append(dict(测量种子=seed,全周期请求与采样轨迹一致=match))
        print(comparisons,flush=True)
        (out/'误报隔离检查.json').write_text(json.dumps(comparisons,ensure_ascii=False,indent=2),encoding='utf8')
        if not all(row['全周期请求与采样轨迹一致'] for row in comparisons):
            return 1
    return 0 if all(r['通过'] for r in records) else 1


if __name__=='__main__':
    raise SystemExit(main())
