"""Reproduce fixed-route controls with separate feedback and actuator factors."""
import concurrent.futures
import json
import os
import subprocess
import sys
from pathlib import Path

FOLDER=Path(__file__).resolve().parent
REPO=FOLDER.parents[1]
CODE=REPO/'第一阶段的代码2'
CONFIG=CODE/'参数设置/内环能力协调_20261121/独立噪声.json'
DATA=REPO/'数据/05_其他实验/工程补强_20261122'
PAIR=[
    ('执行器_理想反馈','ideal',True),
    ('理想执行器_噪声时延','local_imu_delay',False),
    ('执行器_噪声时延','local_imu_delay',True),
]

def execute(case):
    label,condition,actuator=case
    experiment=json.loads(CONFIG.read_text(encoding='utf-8'))
    experiment['用途']='同一现行山地路线与冻结控制增益，分离执行器滞后和反馈噪声时延。仿真假设，不是台架标定。'
    experiment['执行器']['启用']=actuator
    p=FOLDER/(label+'.json')
    p.write_text(json.dumps(experiment,ensure_ascii=False,indent=2),encoding='utf-8')
    cmd=[sys.executable,str(CODE/'synchronous_transport.py'),'--mission','mountain',
        '--controller','spread_integral','--condition',condition,'--seed','6100',
        '--profile','参数设置/重载张开队形研究配置/profile.json',
        '--experiment',str(p),'--output-kind','工程补强_20261122/'+label]
    parent=DATA/label
    existing=set(parent.glob('第*'))
    with (FOLDER/(label+'.log')).open('w',encoding='utf-8') as f:
        result=subprocess.run(cmd,cwd=CODE,stdout=f,stderr=subprocess.STDOUT,env=dict(os.environ,MPLBACKEND='Agg'))
    output=next(iter(set(parent.glob('第*'))-existing),None)
    v={'工况':label,'命令':cmd,'退出码':result.returncode,'目录':str(output) if output else None}
    if output and (output/'结果摘要.json').exists():
        v['结果']=json.loads((output/'结果摘要.json').read_text(encoding='utf-8'))
    print(json.dumps(v,ensure_ascii=False),flush=True)
    return v

if __name__=='__main__':
    with concurrent.futures.ThreadPoolExecutor(3) as pool:
        records=list(pool.map(execute,PAIR))
    (FOLDER/'大机隔离运行索引.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')
