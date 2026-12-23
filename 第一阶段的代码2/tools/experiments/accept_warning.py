"""Offline allocation warning replay on fixed 251 s trajectories. No progress updates."""
import sys
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
from accept_trial import ROOT,OUT
from accept_summary import read,snapshot
from plan_grade_report import table,first_time,save,slew_audit
from plan_direction import DirectionWarning
import numpy as np

def audit(r,team):
    p=ROOT.parent/r['原始记录']
    log=table(p,'未知扰动反馈',[0,1,2,6,7,8,23,24])
    obs=table(p,'测力闭环诊断',[0,*range(5,14)])
    t=log[:,0]
    np.testing.assert_allclose(obs[:,0],t,atol=1.e-7,rtol=0.)
    assert (log[:,7]==1.).all()
    # Fixed progress, zero progress acceleration throughout.
    targets,_=slew_audit(p,team,np.column_stack((log[:,6:],np.zeros(len(t)))))
    sensor=DirectionWarning()
    warn=np.zeros(len(t),bool)
    for i,row in enumerate(log):
        valid=bool(row[3:6].all() and np.isfinite(row[1]))
        k=int(round(row[1]/.01)) if valid else 0
        assert 0<=k<=i
        pred=sensor.step(t[i]+2.,row[1],obs[i,1:].reshape(3,3),targets[k],valid)
        warn[i]=pred is not None and pred[1].max()>=10.
    # Scoring only. Validate reconstructed target against logged directions.
    d=table(p,'控制误差诊断',[0,5,15,25,11,12,13,21,22,23,31,32,33])
    vector=targets[np.rint((d[:,0]+2.)/.01).astype(int)]
    np.testing.assert_allclose(-d[:,4:].reshape(-1,3,3),vector/np.linalg.norm(vector,axis=2,keepdims=True),atol=1.e-6,rtol=0.)
    actual=first_time(d[:,0],d[:,1:4].max(axis=1)>10.)
    first=first_time(t,(t>=0.)&warn)
    start=None
    if actual is not None:
        k=int(round((actual+2.)/.01))
        if warn[k]:
            while k>0 and warn[k-1]:k-=1
            start=t[k]
    return dict(风场=r['风场'],预算=r['预算'],首报秒=first,首超绳向秒=actual,
                连续至超限起点秒=start,连续提前秒=None if start is None else actual-start,
                有报无超限=first is not None and actual is None,
                超限前无预警=actual is not None and (first is None or first>=actual),
                累计报警秒=warn[t>=0].sum()*.01,首次位置超限秒=r['首次位置超限秒'])

if __name__=='__main__':
    from plan_force_balance import model_for_d
    _,team=model_for_d()
    rows=[audit(r,team) for r in read(OUT/'完整闭环验收.csv') if r['方案']=='前导']
    assert len(rows)==12
    save(OUT/'候选绳向预警复核.csv',rows)
    snapshot()
