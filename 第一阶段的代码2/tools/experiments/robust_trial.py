"""Paired E11/E12 gyro and payload inertia sensitivity. One run per process."""
import sys
from pathlib import Path
from copy import copy
from unittest.mock import patch
import hashlib
import json
import numpy as np
if sys.platform=='win32' and __name__=='__main__':
    from local_offline import install
    install()
from margin_trials import ROOT,spec as base

KIND='角冲量抗噪_20261217'
OUT=ROOT.parent/'报告'/KIND
DATA=ROOT.parent/'数据/05_其他实验'/KIND
groups=[]
for label,seed,gyro,pose,inertia in [
        ('角速噪声',6100,.01,0.,1.),('惯量偏差',6100,0.,0.,1.05),
        ('组合甲',6100,.01,.1,1.05),('组合乙',6106,.01,.1,1.05),
        ('无附加误差',6100,0.,0.,1.)]:
    for v in (11,12):
        groups.append(dict(名称=f'{label}_E{v}',版本=v,种子=[seed,seed+1141],角速=gyro,姿态=pose,惯量比=inertia))

def spec(index):
    r=groups[index]
    job=base('开发1')
    job.seed,job.wind_seed=r['种子']
    job.output_kind=KIND+'/'+r['名称']
    cfg=job.case_config
    cfg.update(姿态标准差_度=r['姿态'],角速度标准差_弧度每秒=r['角速'])
    if r['惯量比']!=1.:
        cfg.update(真实对象={'惯量附加比例':r['惯量比']},参数已知=False)
    cfg['未知扰动控制'].update(版本=r['版本'],平衡分配=[.8,.28,50.,.8],单绳容错={'正交残差上限_牛米':12.})
    if r['版本']==12:
        cfg['未知扰动控制']['单绳容错']['角动量样本数']=21
    cfg['标量测力'].update(失效区间=[[2,127.,129.]],时延_秒=.04)
    return job

def checked_profile(original):
    """Validate every nominal quantity and the one allowed plant deviation separately."""
    def check(cfg,true_path,path,pp,pu,cp,cu,policy):
        if '真实对象' not in cfg:
            return original(cfg,true_path,path,pp,pu,cp,cu,policy)
        if (cfg['真实对象']!={'惯量附加比例':1.05} or cfg.get('参数已知') is not False
                or not np.allclose(pp.I,1.05*cp.I,rtol=0,atol=1.e-9)
                or not np.allclose(pp.invI@pp.I,np.eye(3),rtol=0,atol=1.e-9)):
            raise ValueError('非预定惯量对照')
        nominal=copy(pp)
        nominal.I=pp.I/1.05
        nominal.invI=np.linalg.inv(nominal.I)
        baseline=original({k:v for k,v in cfg.items() if k!='真实对象'},true_path,path,nominal,pu,cp,cu,policy)
        baseline['载荷惯量']=cp.I.tolist()
        return baseline  # nominal only. Actual plant and estimate are in 实际生效参数
    return check

def run_one(i):
    import mountain_profile,partial_tension
    from synchronous_transport import run
    job=spec(i)
    r=groups[i]
    if list((DATA/r['名称']).glob('第*')):
        raise FileExistsError(r['名称'])
    observer=partial_tension.PartialObserver
    files=[Path(__file__),Path(partial_tension.__file__)]
    if r['版本']==12:
        import window_tension
        observer=window_tension.WindowObserver
        files.append(Path(window_tension.__file__))
    sources={f.name:f.read_bytes() for f in files}
    # Scoped registration keeps the older source snapshots and default entry intact.
    with patch.object(mountain_profile,'configure_case',checked_profile(mountain_profile.configure_case)), \
         patch.object(partial_tension,'PartialObserver',observer):
        folder,result=run(job)
    folder=Path(folder)
    for name,data in sources.items():
        (folder/name).write_bytes(data)
    record=dict(试验=r,观测器=observer.__name__,名义基准说明='实际惯量见实际生效参数',
                SHA256={n:hashlib.sha256(d).hexdigest() for n,d in sources.items()})
    (folder/'角冲量试验.json').write_text(json.dumps(record,ensure_ascii=False,indent=2),encoding='utf8')
    print('FINISHED',r['名称'],result.get('最大位置误差_米'),result.get('异常'),result.get('统一验收通过'),flush=True)

if __name__=='__main__':
    i=int(sys.argv[1])
    if not 0<=i<len(groups):raise IndexError(i)
    run_one(i)
