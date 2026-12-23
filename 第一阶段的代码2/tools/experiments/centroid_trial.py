"""Offline native RotorTM. Only this experiment injects the hidden weak vehicle."""
import sys, gc, json, hashlib
from pathlib import Path
from unittest.mock import patch
if sys.platform=='win32' and __name__=='__main__':
    from local_offline import install
    install()
import independent_trial as old
from independent_trial import ROOT
KIND='质心与绳投影预测_20261222'
DATA=ROOT.parent/'数据/05_其他实验'/KIND

def trial(slot,scale,tag,mode,seed):
    import partial_tension,blind_transport,support_clock,support_core,support_team,reserve_tracking
    import centroid_support,centroid_plan,centroid_team as ctl
    import force_horizon,horizon_team,impulse_support
    import horizontal_team
    params=ctl.options(mode)
    from synchronous_transport import run,ControlPolicy
    if slot not in (1,2,3) or not 0<=scale<=1.45 or not tag.isalnum():raise ValueError()
    if seed not in (7241,7242,7246,7247):raise ValueError('仅开发种子')
    job=old.spec(10+slot)
    job.seed=seed-1141
    job.wind_seed=seed
    name=f'{tag}{mode}_{seed}_单机{slot}_风速{scale:g}'
    if (DATA/name).exists():raise FileExistsError(name)
    job.output_kind=KIND+'/'+name
    job.case_config['全系统气动']['风廊风速倍率']=scale
    job.case_config['未知扰动控制']=dict(组='E',版本=19,参考秒=201.,平衡分配=True,单绳容错={'入口复用':True},
        说明='仅借用旧入口，外环由支撑分配替代，不启用单绳容错和旧积分',配置=params,消融=mode)
    files=[Path(m.__file__) for m in (centroid_support,centroid_plan,impulse_support,force_horizon,horizon_team,ctl,horizontal_team,support_core,support_team,support_clock,reserve_tracking,old)]+[Path(__file__)]
    src={f.name:f.read_bytes() for f in files}
    state=gc.isenabled()
    try:
        gc.disable()
        with patch.object(blind_transport,'Route',support_clock.SupportClock), \
             patch.object(support_team,'OPTIONS',params), \
             patch.object(support_team,'initial',centroid_support.initial), \
             patch.object(support_team,'core',centroid_support.core), \
             patch.object(partial_tension,'PartialTeam',ctl.CentroidTeam), \
             patch.object(ControlPolicy,'command',ctl.command):
            folder,result=run(job)
    finally:
        if state:gc.enable()
    folder=Path(folder)
    for n,b in src.items():(folder/'控制源码快照'/n).write_bytes(b)
    meta=dict(实际外环='CentroidTeam',模式=mode,参数=params,实际积分=False,实际单绳容错=False,衰减机号=slot,倍率=scale,风场种子=seed,测量种子=job.seed,版本=19,
              源码={n:hashlib.sha256(b).hexdigest() for n,b in src.items()})
    (folder/'支撑试验.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf8')
    print(folder,result.get('最大位置误差_米'),result.get('异常'),result.get('统一验收通过'),flush=True)
if __name__=='__main__':trial(int(sys.argv[1]),float(sys.argv[2]),sys.argv[3],sys.argv[4],int(sys.argv[5]))
