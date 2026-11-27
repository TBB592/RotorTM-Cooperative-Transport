import os, json, sys, subprocess, concurrent.futures
from pathlib import Path
folder=Path(__file__).resolve().parent
root=folder.parents[1]
script=root/'第一阶段的代码2/tools/experiments/large_mountain_ground_cycle.py'
env=dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1', MPLBACKEND='Agg', PYTHONUTF8='1')
env['PYTHONPATH']=str(Path(os.environ['LOCALAPPDATA'])/'SmallUAV'/'MuJoCo')

def execute(job):
    case,seed=job
    command=[sys.executable,str(script),'--condition',case,'--seed',str(seed)]
    log=folder/(case+'_'+str(seed)+'_接触退出水平环.log')
    with log.open('w',encoding='utf-8') as f:
        result=subprocess.run(command,stdout=f,stderr=subprocess.STDOUT,env=env)
    row={'工况':case,'命令':command,'退出码':result.returncode,'日志':log.name}
    lines=log.read_text(encoding='utf-8').splitlines()
    if lines and lines[-1].startswith('{'):
        row.update(目录=lines[-2],结果=json.loads(lines[-1]))
    print(case,seed,result.returncode,row.get('结果',{}).get('异常'),flush=True)
    return row

if __name__=='__main__':
    cases=[(case,6100) for case in ('ideal','noise','noise_delay','noise_delay_actuator')]
    cases += [(case,seed) for seed in (6101,6102) for case in ('noise','noise_delay')]
    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        records=list(pool.map(execute,cases))
    (folder/'接触退出水平环复验索引.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')
