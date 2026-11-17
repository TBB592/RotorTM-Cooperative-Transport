from pathlib import Path
import sys,json,time,numpy as np
for root in Path(__file__).resolve().parents:
    if (root/'project_paths.py').is_file():sys.path.insert(0,str(root));break
from project_paths import ROOT
from synchronous_transport import load_parameters,UpstreamPlant
from coupled_nmpc import CoupledNMPC
from figure_eight import FigureEightMission
p,u=load_parameters(ROOT/'参数设置/三机刚性箱体_级联带宽设计/profile.json');plant=UpstreamPlant(p,u);mission=FigureEightMission(laps=1)
records=[]
for mode in ['exact','gauss-newton','limited-memory']:
    start=time.perf_counter();solver=CoupledNMPC(p,u,curvature=mode,expand=True);construction=time.perf_counter()-start
    results=[]
    for t in [0.,.2,.4,.6,.8]:
        try:
            a=solver.command(plant.state,mission,t);results.append({'耗时_秒':a['seconds'],'约束越界':a['violation'],'迭代':a['iterations']})
        except Exception as exc:
            results.append({'异常':repr(exc),'失败现场':getattr(solver,'last_failure',None)});break
    records.append({'模式':mode,'构建_秒':construction,'设置':solver.configuration(),'实际求解':results})
from data_paths import group_path
out=group_path(ROOT.parent/'数据','箱体NMPC实际应用_20261110');out.mkdir(parents=True,exist_ok=True)
(out/'求解器实测比较.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(records,ensure_ascii=False),flush=True)
