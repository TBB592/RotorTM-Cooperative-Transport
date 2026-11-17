"""Matched exploratory experiments, not a generality certification."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import argparse,json,subprocess,sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path


def worker(controller,condition,budget):
    from types import SimpleNamespace
    from synchronous_transport import run
    from error_analysis import export_error_report
    from uav_data_report import export_uav_report
    args=SimpleNamespace(controller=controller,condition=condition,seed=1,dt=.005,laps=1,
        mission='eight',output_kind='约束分配验证_20261106',
        allocation_settings={'budget_ratio':budget} if controller=='allocated_filtered' else None)
    out,result=run(args)
    if result['样本数']>1:
        export_uav_report(out)
        export_error_report(out)
    return result


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--single',nargs=3);args=ap.parse_args()
    if args.single:
        result=worker(args.single[0],args.single[1],float(args.single[2]))
        raise SystemExit(1 if result.get('异常') else 0)
    else:
        from literature_basis import BASE
        root=group_path(BASE.parent/'数据','约束分配验证_20261106');root.mkdir(parents=True,exist_ok=True)
        cases=[(c,s,.95) for s in ['ideal','mass_bias','local_imu_delay'] for c in ['integral_filtered','allocated_filtered']]
        cases.append(('allocated_filtered','ideal',.86))
        def launch(case):
            name='_'.join(map(str,case));log=root/(name+'.log')
            with log.open('w',encoding='utf-8') as f:
                p=subprocess.run([sys.executable,__file__,'--single',*map(str,case)],stdout=f,stderr=subprocess.STDOUT)
            print(name,'进程退出码',p.returncode,flush=True)
            return {'配置':case,'退出码':p.returncode,'日志':str(log)}
        with ThreadPoolExecutor(max_workers=2) as pool:results=list(pool.map(launch,cases))
        (root/'批次进程记录.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
