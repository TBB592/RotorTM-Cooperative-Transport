"""Freeze a single development candidate before native closed-loop comparisons."""
import sys,json,subprocess
from concurrent.futures import ThreadPoolExecutor
from joint_segment import ROOT,OUT,DATA
from accept_trial import digest
from pathlib import Path

def run(case):
    args=[str(k) for k in case]
    code=subprocess.run([sys.executable,'-B',str(ROOT/'tools/experiments/joint_trial.py'),*args],stderr=subprocess.STDOUT,stdout=subprocess.PIPE)
    message=code.stdout.decode('utf8',errors='replace')
    print(args,code.returncode,message[-650:],flush=True)
    if code.returncode:
        (OUT/('_'.join(args)+'失败.txt')).write_text(message,encoding='utf8')
    return code.returncode

def batch(variant):
    from joint_guard import OPTIONS,PRIORITY,LEVEL,GROW
    cases=[[i,variant,'joint_flight'] for i in range(7241,7251)]
    cases.extend([[7241,variant,'joint_flight',j,1,'原预留'] for j in (95,90,85)])
    # Record files before launching, independent of active Git working tree.
    files=list((ROOT/'src/control').glob('joint_*.py'))+list((ROOT/'tools/experiments').glob('joint_*.py'))
    files.extend([ROOT/'tools/experiments/accept_trial.py',ROOT/'src/control/accept_control.py',ROOT/'src/control/plan_box.py',ROOT/'tests/test_joint_flight.py'])
    manifest={}
    OUT.mkdir(parents=True,exist_ok=True)
    for p in files:
        name=p.relative_to(ROOT).as_posix()
        dest=OUT/'代码快照'/name
        dest.parent.mkdir(exist_ok=True,parents=True)
        with dest.open('xb') as out:out.write(p.read_bytes())
        manifest[name]=digest(dest)
    with (OUT/'整程配置.json').open('x',encoding='utf8') as f:
        json.dump(dict(方案=variant,竖向协调轴向=OPTIONS[variant],高度与水平切换=PRIORITY.get(variant,LEVEL.get(variant,GROW.get(variant))),工况=cases,代码=manifest),f,indent=2,ensure_ascii=False)
    with ThreadPoolExecutor(len(cases)) as pool:
        codes=list(pool.map(run,cases))
    if any(codes):raise RuntimeError('至少一场运行异常，检查失败记录')

if __name__=='__main__':batch(sys.argv[1])
