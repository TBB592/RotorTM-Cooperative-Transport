"""Run independent nominal-parameter experiments; reuse compilation, not history."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import argparse,json
from types import SimpleNamespace
from synchronous_transport import BASE,load_parameters,run
from coupled_nmpc import CoupledNMPC
from error_analysis import export_error_report
from uav_data_report import export_uav_report


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--conditions',nargs='+',choices=['ideal','mass_bias','local_imu_delay'],default=['ideal','mass_bias','local_imu_delay'])
    args=parser.parse_args()
    p,u=load_parameters(BASE/'参数设置/论文参考三机科研平台_代理参数/profile.json')
    solver=CoupledNMPC(p,u)
    outputs=[]
    for condition in args.conditions:
        out,result=run(SimpleNamespace(controller='coupled_nmpc',condition=condition,seed=1,dt=.005,laps=1,
            mission='eight',output_kind='耦合NMPC验证_20261106',nmpc_solver=solver))
        if result.get('样本数',0)>1:
            export_uav_report(out);export_error_report(out)
        outputs.append({'目录':str(out),'结果':result})
        if condition=='ideal' and result.get('异常'):
            print('理想工况未通过，停止后续非理想批次；保留实际失败。',flush=True)
            break
    (group_path(BASE.parent/'数据','耦合NMPC验证_20261106/本次候选批次.json')).write_text(json.dumps(outputs,ensure_ascii=False,indent=2),encoding='utf-8')
    raise SystemExit(1 if any(r['结果'].get('异常') for r in outputs) else 0)
