"""Explicit paired transport runs. Does not auto-start the interactive scene."""
import sys
from pathlib import Path
for root in Path(__file__).resolve().parents:
    if (root/'project_paths.py').is_file():sys.path.insert(0,str(root));break
from project_paths import ROOT
from types import SimpleNamespace
from synchronous_transport import run
from transport_acceptance import assess
import argparse,json
ap=argparse.ArgumentParser();ap.add_argument('--condition',default='ideal',choices=['ideal','mass_bias','local_imu_delay']);ap.add_argument('--laps',type=int,default=2);ap.add_argument('--dt',type=float,default=.005);ap.add_argument('--controller',default='allocated_filtered')
a=ap.parse_args()
out,result=run(SimpleNamespace(profile=str(ROOT/'参数设置/三机刚性箱体_级联带宽设计/profile.json'),plant_profile=None,controller=a.controller,condition=a.condition,seed=0,dt=a.dt,laps=a.laps,mission='eight',output_kind='箱体NMPC实际应用_20261110' if a.controller=='coupled_nmpc' else '箱体方案验收_20261110'))
print(json.dumps(assess(out),ensure_ascii=False),flush=True)
if a.controller=='coupled_nmpc':
    from nmpc_report import export_nmpc_report
    export_nmpc_report(out)
