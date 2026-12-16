"""Frozen offline study launcher. Never pick a later success over a first attempt."""
import argparse
from pathlib import Path
import hashlib
import json
import os
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[2]
KIND='协同抗扰_20261215'
DATA=ROOT.parent/'数据/05_其他实验'/KIND
OUT=ROOT.parent/'报告'/KIND
GROUPS=('同机基线','开发验证','冻结验证','消融','单项扰动','深预留','极限预留')


def verify():
    for manifest in ('候选冻结','扩展验证冻结'):
        hashes=json.loads((OUT/(manifest+'.json')).read_text(encoding='utf8'))
        for name,expected in hashes.items():
            path=ROOT/name.replace(chr(92),'/')
            data=path.read_bytes()
            if name=='synchronous_transport.py' and hashlib.sha256(data).hexdigest()!=expected:
                # The E11 integration adds only an opt-in factory and its source snapshot.
                freeze=OUT.parent/'单绳容错_20261215/冻结.json'
                if hashlib.sha256(data).hexdigest()!=json.loads(freeze.read_text(encoding='utf8'))[name]:
                    raise ValueError('未知版本的控制入口')
                for addition in ["                if blind.get('单绳容错'):\n                    from partial_tension import PartialTeam\n                    team_type=PartialTeam\n", "        if blind.get('单绳容错'):\n            config['外部控制源码SHA256']['partial_tension.py']=hashlib.sha256(source_file('partial_tension.py').read_bytes()).hexdigest()\n"]:
                    data=data.replace(addition.encode('utf8'),b'',1)
                print('当前为 E11 兼容入口，剔除两个独立选用分支后核对 E10 原始哈希')
            if hashlib.sha256(data).hexdigest()!=expected:
                raise ValueError('快照不一致，停止启动 '+name)


def launch():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--group',choices=GROUPS)
    cli.add_argument('--index',type=int,help='从零开始，仅用于单组')
    cli.add_argument('--run',action='store_true',help='启动未运行的试验，默认仅核对并列出')
    args=cli.parse_args()
    verify()
    failures=[]
    env=dict(os.environ,PYTHONUTF8='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
    if args.index is not None and args.group is None:
        cli.error('请同时指定组名')
    for group in ([args.group] if args.group else GROUPS):
        jobs=json.loads((OUT/(group+'.json')).read_text(encoding='utf8'))
        if args.index is not None and not 0<=args.index<len(jobs):
            cli.error('编号越界')
        for index,config in enumerate(jobs):
            if args.index is not None and args.index!=index:
                continue
            name=config['名称']
            folder=DATA/group/name
            prior=list(folder.glob('第0001次*'))
            if prior:
                if len(prior)!=1 or not (prior[0]/'阶段统一验收.json').is_file():
                    failures.append((group,index,'首轮不完整，保留现场'))
                    continue
                print(group,index,name,'有首轮记录，跳过')
                continue
            print(group,index,name,'待运行',flush=True)
            if args.run:
                script='local_robust.py' if group in ('深预留','极限预留') else 'local_mission.py'
                code=subprocess.call([sys.executable,'-B','-u',str(Path(__file__).with_name(script)),group,str(index)],cwd=ROOT,env=env)
                if code:
                    failures.append((group,index,code))
    if failures:
        print('本次新运行未通过或记录不全',failures)
        return 1
    return 0


if __name__=='__main__':
    sys.exit(launch())
