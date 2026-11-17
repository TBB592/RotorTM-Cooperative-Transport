"""Reproducible headless box parameter cases, using the same RotorTM plant.

Prepare by default; --run executes explicit independent experiments. Does not
change the interactive default or inject true parameters into the controller.
"""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import argparse,json
from pathlib import Path
from box_profile import build
from literature_basis import BASE

def prepare():
    root=BASE/'参数设置/箱体参数实验'
    cases=[]
    settings=[('标称',{},True),('质量减20_匹配',{'mass':1.12},True),
              ('质量增20_匹配',{'mass':1.68},True),('质量增20_失配',{'mass':1.68},False),
              ('绳长08_匹配',{'rope_lengths':[.8,.8,.8]},True),
              ('绳长12_匹配',{'rope_lengths':[1.2,1.2,1.2]},True),
              ('单绳多2厘米_失配',{'rope_lengths':[1.02,1,1]},False),
              ('偏心配重基准',{'mass':1.2,'ballast_mass':.2},True),
              ('偏心3厘米_匹配',{'mass':1.2,'ballast_mass':.2,'ballast_position':[.21,0,0]},True),
              ('偏心3厘米_失配',{'mass':1.2,'ballast_mass':.2,'ballast_position':[.21,0,0]},False)]
    for name,kw,matched in settings:
        true=build(root/name,**kw)
        estimated=true if matched else root/('偏心配重基准' if name.startswith('偏心') else '标称')/'profile.json'
        cases.append({'名称':name,'真实配置':str(true.relative_to(BASE)),'控制估计配置':str(estimated.relative_to(BASE)),
                      '说明':'参数匹配' if matched else '控制器仅用基准参数，不知道对象变化','已运行':False})
    (root/'实验清单.json').write_text(json.dumps(cases,ensure_ascii=False,indent=2),encoding='utf-8')
    return cases

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--run',action='store_true');ap.add_argument('--case',default=None)
    ap.add_argument('--controller',default='integral_filtered');ap.add_argument('--laps',type=int,default=1)
    args=ap.parse_args();cases=prepare()
    if not args.run:print(json.dumps(cases,ensure_ascii=False,indent=2));return
    from types import SimpleNamespace
    from synchronous_transport import run
    from upstream_analysis import analyze
    chosen=[c for c in cases if args.case is None or c['名称']==args.case]
    if not chosen:raise ValueError('未找到该实验名称')
    results=[]
    for c in chosen:
        out,result=run(SimpleNamespace(profile=str(BASE/c['控制估计配置']),plant_profile=str(BASE/c['真实配置']),
            controller=args.controller,condition='ideal',seed=0,dt=.005,laps=args.laps,mission='eight',output_kind='箱体参数验证'))
        analyze(out);results.append({'实验':c,'目录':str(out),'实际结果':result})
    root=BASE/'参数设置/箱体参数实验'
    (root/'本次执行结果索引.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')

if __name__=='__main__':main()
