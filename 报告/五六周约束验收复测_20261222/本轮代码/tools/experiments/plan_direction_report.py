"""Offline test of a causal direction indicator; no closed-loop benefit assumed."""
import sys
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
import json
import numpy as np
from plan_grade_report import base,ROOT,OUT,table,slew_audit,first,first_time,meta,save
from plan_progress_audit import replay
from plan_direction import DirectionWarning

def trial(seed,team):
    p=base.spec(seed,'D')[1].parent
    log=table(p,'未知扰动反馈',[0,1,2,6,7,8,23,24,25])
    health=table(p,'测力闭环诊断',[0,*range(5,14)])
    t=log[:,0]
    s=replay(t,log[:,-1],201.)
    np.testing.assert_allclose(s[:,:2],log[:,6:8],atol=1.e-7,rtol=0.)
    np.testing.assert_allclose(health[:,0],t,atol=1.e-7,rtol=0.)
    targets,rate=slew_audit(p,team,s)
    detector=DirectionWarning()
    peaks=np.full((len(t),2),np.nan)
    for i,row in enumerate(log):
        stamp=row[1]
        valid=row[3:6].all() and np.isfinite(stamp)
        index=int(round(stamp/.01)) if valid else 0
        assert 0<=index<=i
        y=detector.step(t[i]+2.,stamp,health[i,1:].reshape(3,3),targets[index],valid)
        if y is not None:
            peaks[i]=np.max(y,axis=1)
    # Only below this point use the postflight labels for assessment.
    diag=table(p,'控制误差诊断',[0,5,15,25])
    dirs=table(p,'控制误差诊断',[0,11,12,13,21,22,23,31,32,33])
    indices=np.rint((dirs[:,0]+2.)/.01).astype(int)
    vector=targets[indices]
    np.testing.assert_allclose(-dirs[:,1:].reshape(-1,3,3),vector/np.linalg.norm(vector,axis=2,keepdims=True),
                               atol=1.e-6,rtol=0.)
    actual=first_time(diag[:,0],diag[:,1:].max(axis=1)>10.)
    active=t>=0.
    event=first(active&(peaks[:,1]>=10.))
    before=first_time(t,active&(peaks[:,0]>=10.))
    start=None if event is None else t[event]
    lead=None if start is None or actual is None else actual-start
    trace=np.column_stack([t,peaks,s[:,1],log[:,-1]])
    np.savetxt(OUT/f'{seed}绳向风险.csv',trace[active],delimiter=',',fmt='%.10g',encoding='utf-8-sig',
        header='任务秒,同步绳向误差峰值度,短时外推峰值度,原进度速率,原速率目标')
    return dict(风场=seed,实际首次超10度秒=actual,延迟测量首次超10度秒=before,首次预警秒=start,
                首报相对超限提前秒=lead,首次预警时进度速率=None if event is None else s[event,1],
                首次预警时目标=None if event is None else log[event,-1],外推峰值度=np.nanmax(peaks[active,1]),
                触发累计秒=np.count_nonzero(active&(peaks[:,1]>=10.))*.01,
                实际峰值度=diag[:,1:].max(),绳力目标变化率峰值牛每秒=rate)

def main():
    from plan_timing import build
    from mountain_mission import make_mountain_mission
    from blind_transport import Route
    from equilibrium import EquilibriumTeam
    policy,_,_,_=build()
    task=json.loads((ROOT/'参数设置/运输任务/山地圆柱运输任务.json').read_text(encoding='utf8'))
    path,_=make_mountain_mission(task)
    settings=meta(base.spec(7241,'D')[1].parent,'初始参数与来源')['研究实验配置']['未知扰动控制']
    model=EquilibriumTeam(Route(path,201.),policy.p,policy.u,settings)
    OUT.mkdir(exist_ok=True,parents=True)
    rows=[]
    for seed in base.SEEDS:
        row=trial(seed,model)
        print(row,flush=True)
        rows.append(row)
    save(OUT/'绳向风险复核.csv',rows)

if __name__=='__main__':main()
