"""Week 5/6 development only. Controlled injections stay in this runner."""
import hashlib
import json
from pathlib import Path
import sys
from unittest.mock import patch
import numpy as np

if sys.platform=='win32' and __name__=='__main__':
    from local_offline import install
    install()
import matched_trial as previous
from matched_trial import ROOT
KIND='双侧动量与衰减_20261217'
OUT=ROOT.parent/'报告'/KIND
DATA=ROOT.parent/'数据/05_其他实验'/KIND

groups=[]
def register(label,v=14,base=4,torque=0.,noise=.5,loss=0,fault=True,policy='常规'):
    groups.append(dict(名称=label+'_E'+str(v),版本=v,配对=base,附加力矩=torque,测力噪声=noise,
                       衰减机号=loss,缺测=fault,策略=policy))

register('平行力矩',13,4,10.)
register('组合力矩',13,2,-10.)
register('测力2N',13,noise=2.,fault=False)
for k in [4,0,1,2,3]:
    register(previous.groups[k]['名称'].split('_')[0],base=k)
register('平行力矩',base=4,torque=10.)
register('组合力矩',base=2,torque=-10.)
register('测力2N',noise=2.,fault=False)
for i in (1,2,3):
    register(f'单机{i}衰减',loss=i,fault=False)
register('正交力矩',torque=15.)
register('正交力矩',13,torque=15.)

# Original development runs are retained with their failure records.
# Only the single-dropout estimator referenced an untrimmed 41-frame buffer.
for k in (3,4,5,6,7,8,9,14):
    groups[k]['名称']+='_修正'

def spec(i):
    g=groups[i]
    job=previous.spec(g['配对'])
    job.output_kind=KIND+'/'+g['名称']
    cfg=job.case_config
    cfg['未知扰动控制']['版本']=g['版本']
    cfg['标量测力']['噪声_牛']=g['测力噪声']
    if not g['缺测']:cfg['标量测力']['失效区间']=[]
    if g['衰减机号']:cfg['执行器']['可用推力比例'][g['衰减机号']-1]=.85
    return job


def moment(t,gain):
    # Fixed BODY axis of the nominal second line, or orthogonal body z.
    # Injection in mission time; smooth onset and release, independent of observer.
    if not gain:return np.zeros(3)
    axis=np.array([0.,0.,1.]) if gain==15. else np.array([np.sqrt(.75),.5,0.])
    phase=np.clip(min(t-124.5,127.5-t)/.4,0.,1.)
    return axis*gain*(.5-.5*np.cos(np.pi*phase))


def physical(original,gain):
    def evaluate(self,x,t,p,slack):
        force,torque,air=original(self,x,t,p,slack)
        extra=moment(t,gain)
        self.moment=self.moment+extra
        return force,torque+extra,air
    return evaluate


def run_one(i):
    import mountain_profile,mountain_physics,partial_tension,window_tension,matched_tension
    from synchronous_transport import run
    job=spec(i)
    g=groups[i]
    if list((DATA/g['名称']).glob('第*')):raise FileExistsError(g['名称'])
    team=partial_tension.PartialTeam
    obs=matched_tension.MatchedObserver
    modules=[previous,previous.previous,partial_tension,window_tension,matched_tension]
    if g['版本']==14:
        import independent_tension
        team=independent_tension.ImpulseTeam
        obs=independent_tension.ImpulseObserver
        modules.append(independent_tension)
    files=[Path(m.__file__) for m in modules]+[Path(__file__)]
    sources={f.name:f.read_bytes() for f in files}
    with patch.object(mountain_profile,'configure_case',previous.checked_profile(mountain_profile.configure_case)), \
         patch.object(mountain_physics.AirLoads,'evaluate',physical(mountain_physics.AirLoads.evaluate,g['附加力矩'])), \
         patch.object(partial_tension,'PartialObserver',obs), patch.object(partial_tension,'PartialTeam',team):
        folder,result=run(job)
    folder=Path(folder)
    (folder/'附加源码').mkdir()
    for name,data in sources.items():
        (folder/'附加源码'/name).write_bytes(data)
    info=dict(试验=g,观测器=obs.__name__,控制器=team.__name__,
              SHA256={n:hashlib.sha256(d).hexdigest() for n,d in sources.items()})
    (folder/'双侧试验.json').write_text(json.dumps(info,ensure_ascii=False,indent=2),encoding='utf8')
    print('FINISHED',g['名称'],result.get('最大位置误差_米'),result.get('异常'),result.get('统一验收通过'),flush=True)

if __name__=='__main__':
    i=int(sys.argv[1])
    if not 0<=i<len(groups):raise IndexError(i)
    run_one(i)
