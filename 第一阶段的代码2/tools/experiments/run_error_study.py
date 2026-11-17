"""Predeclared independent paired simulations; no change of global settings."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
from pathlib import Path
from types import SimpleNamespace
from concurrent.futures import ProcessPoolExecutor,as_completed
import json,traceback,hashlib,time

BASE=PROJECT_ROOT
ROOT=group_path(BASE.parent/'数据','误差分析验证_20261105')

def worker(case):
    import synchronous_transport as sim
    args=SimpleNamespace(controller=case['controller'],condition=case['condition'],seed=case['seed'],dt=case.get('dt',.005),laps=1,mission='eight',output_kind='误差分析验证_20261105')
    folder,result=sim.run(args)
    item={'case':case,'folder':str(folder),'result':result}
    if result.get('样本数',0)>1:
        from error_analysis import export_error_report
        item['analysis']=export_error_report(folder)
    return item

def main():
    ROOT.mkdir(parents=True,exist_ok=True)
    cases=[]
    for condition in ['ideal','mass_bias']:
        for controller in ['integral_filtered','composite_filtered']:
            cases.append(dict(controller=controller,condition=condition,seed=0))
    # Fixed gain/c chosen before these seeds; not tuned using their results.
    for seed in range(1,7):
        for controller in ['integral_filtered','composite_filtered']:
            cases.append(dict(controller=controller,condition='local_imu_delay',seed=seed))
    cases.extend([dict(controller='composite_filtered',condition='mass_bias',seed=0,dt=.0025),
                  dict(controller='composite_filtered',condition='sensor_delay',seed=0)])
    manifest={'说明':'参数预先锁定；种子0开发检查、1至6为配对噪声重复。单圈约60.55s；同一动力学/轨迹/总推力约束。未生成完整ROS bag。','cases':cases,
              '源码SHA256':{f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in [source_file('control_candidates.py'),source_file('synchronous_transport.py'),source_file('error_analysis.py')]}}
    (ROOT/'预定实验矩阵.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
    indexfile=ROOT/'实验索引.json'
    records=json.loads(indexfile.read_text(encoding='utf-8')) if indexfile.exists() else []
    completed={json.dumps(r['case'],sort_keys=True) for r in records}
    pending=[c for c in cases if json.dumps(c,sort_keys=True) not in completed]
    with ProcessPoolExecutor(max_workers=2) as pool:
        futures={pool.submit(worker,c):c for c in pending}
        for future in as_completed(futures):
            case=futures[future]
            try:item=future.result()
            except Exception:item={'case':case,'exception':traceback.format_exc()}
            records.append(item)
            indexfile.write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')
            print('COMPLETED',len(records),'/',len(cases),case,flush=True)
    print('STUDY FINISHED',ROOT,flush=True)

if __name__=='__main__':main()
