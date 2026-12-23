"""Fixed-clock D only. Independent selectors for published design floor and plant."""
import sys
import argparse
import json
from pathlib import Path
from contextlib import redirect_stdout,ExitStack
from unittest.mock import patch
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
from plan_grade import base,ratios,ROOT
from plan_timing import digest

NAME='五六周约束验收复测_20261222'
OUT=ROOT.parent/'报告'/NAME
DATA=ROOT.parent/'数据/05_其他实验'/NAME
MARGINS={'原预留':.055,'保守九成':.101,'保守八五':.1501}

def trial(seed,budget,physical,index,variant='D'):
    job,source=base.spec(seed,'D')
    b=job.case_config['未知扰动控制']
    b['余量控制']['预留比例']=MARGINS[budget]
    if physical!=100:
        job.case_config['执行器']['可用推力比例']=ratios(physical,index)
    elif index!=0:raise ValueError('原动力机号应为0')
    if not variant.isalnum():raise ValueError(variant)
    job.output_kind=f'{NAME}/{variant}/{seed}_{budget}_{physical}_{index}'
    return job,source

def run(seed,budget,physical,index,variant):
    import native_inner_force,plan_box
    job,source=trial(seed,budget,physical,index,variant)
    dest=ROOT.parent/'数据/05_其他实验'/job.output_kind
    dest.parent.mkdir(exist_ok=True,parents=True)
    files=[Path(__file__),Path(plan_box.__file__),Path(native_inner_force.__file__)]
    with ExitStack() as ctx:
        ctx.enter_context(redirect_stdout(ctx.enter_context(dest.with_suffix('.log').open('x',encoding='utf8'))))
        ctx.enter_context(patch.object(base,'spec',return_value=(job,source)))
        ctx.enter_context(patch.object(native_inner_force,'small_box_least_squares',plan_box.solve_three))
        if variant!='D':
            import accept_control,equilibrium
            files.append(Path(accept_control.__file__))
            ctx.enter_context(patch.object(equilibrium,'EquilibriumTeam',accept_control.choose(variant)))
        base.run_one(seed,'D')
    codes={}
    for p in files:
        dst=dest/'试验代码'/p.name
        dst.write_bytes(p.read_bytes())
        codes[p.name]=digest(dst)
    (dest/'验收设置.json').write_text(json.dumps(dict(风场=seed,设计预算=budget,物理档位=physical,
        物理机号=index,候选=variant,附加代码=codes),ensure_ascii=False,indent=2),encoding='utf8')

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('seed',type=int)
    ap.add_argument('budget',choices=MARGINS)
    ap.add_argument('physical',type=int)
    ap.add_argument('index',type=int)
    ap.add_argument('variant',nargs='?',default='D')
    run(**vars(ap.parse_args()))
