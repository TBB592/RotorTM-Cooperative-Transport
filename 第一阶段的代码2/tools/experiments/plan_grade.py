"""Fixed D, same control information and reserve for all plant grades."""
import sys
import hashlib
import json
import argparse
from pathlib import Path
from unittest.mock import patch
from contextlib import redirect_stdout
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
import plan_allocation_trial as base

NAME='五六周动力分级与阶段交接_20261222'
ROOT=base.ROOT
DATA=ROOT.parent/'数据/05_其他实验'/NAME
OUT=ROOT.parent/'报告'/NAME
GRADES=[(level,i) for level in (95,90,85) for i in range(4)]

def ratios(level,i):
    if (level,i) not in GRADES:
        raise ValueError('降额组合无效')
    return [level/100 if i in (0,j) else 1. for j in (1,2,3)]

def label(level,i):
    return f'{level}级'+(f'{i}号' if i else '全队')

def run(batch,level,i):
    if not batch.isalnum():raise ValueError(batch)
    name=label(level,i)
    job,src=base.spec(7241,'D')
    job.case_config['执行器']['可用推力比例']=ratios(level,i)
    job.output_kind=f'{NAME}/{batch}/{name}'
    dest=DATA/batch/name
    with patch.object(base,'spec',return_value=(job,src)):
        base.run_one(7241,'D')
    code=Path(__file__).read_bytes()
    (dest/'试验代码'/Path(__file__).name).write_bytes(code)
    (dest/'分级入口摘要.txt').write_text(hashlib.sha256(code).hexdigest(),encoding='ascii')

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('batch')
    ap.add_argument('level',type=int)
    ap.add_argument('vehicle',type=int)
    a=ap.parse_args()
    parent=DATA/a.batch
    if not a.batch.isalnum():raise ValueError(a.batch)
    parent.mkdir(parents=True,exist_ok=True)
    with (parent/(label(a.level,a.vehicle)+'.log')).open('x',encoding='utf-8') as f,redirect_stdout(f):
        run(a.batch,a.level,a.vehicle)
