from pathlib import Path
import sys,argparse,json
for root in Path(__file__).resolve().parents:
    if (root/'project_paths.py').exists():sys.path.insert(0,str(root));break
from project_paths import ROOT
from synchronous_transport import load_parameters,run
from coupled_nmpc import CoupledNMPC
from types import SimpleNamespace
from transport_acceptance import assess
from nmpc_report import export_nmpc_report
ap=argparse.ArgumentParser();ap.add_argument('--condition',default='mass_bias');ap.add_argument('--laps',type=int,default=1);ap.add_argument('--offset',choices=['on','off'],default='on');ap.add_argument('--warm',choices=['on','off'],default='on');a=ap.parse_args()
profile=ROOT/'参数设置/三机刚性箱体_级联带宽设计/profile.json';p,u=load_parameters(profile)
solver=CoupledNMPC(p,u,expand=True,curvature='gauss-newton',offset_compensation=a.offset=='on',warm_start=a.warm=='on')
out,result=run(SimpleNamespace(profile=str(profile),plant_profile=None,controller='coupled_nmpc',condition=a.condition,seed=0,dt=.005,laps=a.laps,mission='eight',nmpc_solver=solver,output_kind='箱体NMPC改进验证_20261110'))
print(json.dumps(assess(out),ensure_ascii=False),flush=True);print(json.dumps(export_nmpc_report(out)['分阶段求解耗时'],ensure_ascii=False),flush=True)
