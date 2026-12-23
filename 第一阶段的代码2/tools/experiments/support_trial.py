"""Offline native RotorTM. Only this experiment injects the hidden weak vehicle."""
import sys, gc, json, hashlib
from pathlib import Path
from unittest.mock import patch
if sys.platform=='win32' and __name__=='__main__':
    from local_offline import install
    install()
import independent_trial as old
from independent_trial import ROOT
KIND='盲衰减支撑分配_20261221'
DATA=ROOT.parent/'数据/05_其他实验'/KIND

def trial(slot,scale,tag):
    import partial_tension,blind_transport,support_clock,support_core,support_team,reserve_tracking
    from synchronous_transport import run,ControlPolicy
    if slot not in (1,2,3) or not 0<=scale<=1.45 or not tag.isalnum():raise ValueError()
    job=old.spec(10+slot)
    name=f'{tag}_单机{slot}_风速{scale:g}'
    if (DATA/name).exists():raise FileExistsError(name)
    job.output_kind=KIND+'/'+name
    job.case_config['全系统气动']['风廊风速倍率']=scale
    job.case_config['未知扰动控制']=dict(组='E',版本=15,参考秒=201.,平衡分配=True,单绳容错={'入口复用':True},
        说明='仅借用旧入口，外环由支撑分配替代，不启用单绳容错和旧积分',配置=support_team.OPTIONS)
    files=[Path(m.__file__) for m in (support_core,support_team,support_clock,reserve_tracking,old)]+[Path(__file__)]
    src={f.name:f.read_bytes() for f in files}
    state=gc.isenabled()
    try:
        gc.disable()
        with patch.object(blind_transport,'Route',support_clock.SupportClock), \
             patch.object(partial_tension,'PartialTeam',support_team.SupportTeam), \
             patch.object(ControlPolicy,'command',support_team.command):
            folder,result=run(job)
    finally:
        if state:gc.enable()
    folder=Path(folder)
    for n,b in src.items():(folder/'控制源码快照'/n).write_bytes(b)
    meta=dict(实际外环='SupportTeam',实际积分=False,实际单绳容错=False,衰减机号=slot,倍率=scale,
              源码={n:hashlib.sha256(b).hexdigest() for n,b in src.items()})
    (folder/'支撑试验.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf8')
    print(folder,result.get('最大位置误差_米'),result.get('异常'),result.get('统一验收通过'),flush=True)
if __name__=='__main__':trial(int(sys.argv[1]),float(sys.argv[2]),sys.argv[3])
