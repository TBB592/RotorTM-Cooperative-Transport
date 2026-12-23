"""Estimator bench tests, independent of the full trajectory and flight success."""
import csv
import numpy as np
from robust_trial import OUT,ROOT,spec
from mountain_profile import independent_parameters
from axial_cells import DiagnosedPacket
from partial_tension import PartialObserver,reconstruct
from window_tension import WindowObserver
from matched_tension import MatchedObserver


def bench():
    cfg=spec(1).case_config
    p,_=independent_parameters(ROOT/'参数设置'/cfg['重载基准'])
    settings=cfg['未知扰动控制']
    rho=p.rho_vec_list.T
    angle=np.deg2rad(25.)
    q=rho.copy()
    q[:,2]=0.
    q*=np.sin(angle)/np.linalg.norm(q,axis=1,keepdims=True)
    q[:,2]=np.cos(angle)
    tension=np.full(3,p.mass*p.grav/(3*np.cos(angle)))
    arms=np.cross(rho,q)
    state=np.zeros((4,13))
    state[:,6]=1.
    state[1:,:3]=rho+q*5
    rows=[]
    for i in range(3):
        valid=np.arange(3)!=i
        readings=np.where(valid,tension,np.nan)
        # These are static moment-equation counterexamples, not simulated flights.
        for label,v in [('平行',arms[i]/np.linalg.norm(arms[i])),('正交',np.array([0.,0.,1.]))]:
            for m in (0.,5.,10.,15.):
                value,residual=reconstruct(q,rho,tension@arms+m*v,readings,i,12.)
                rows.append(dict(试验='静态方程',绳号=i+1,扰动力矩方向=label,附加力矩_牛米=m,
                    正交残差_牛米=residual,力臂_米=np.linalg.norm(arms[i]),
                    是否接纳=bool(np.isfinite(value)),重建偏差_牛=value-tension[i] if np.isfinite(value) else None))
        for kind in (PartialObserver,WindowObserver,MatchedObserver):
            obs=kind(p,settings)
            rng=np.random.default_rng(6100)
            for k in range(225):
                state[0,10:13]=rng.normal(0.,.01,3)
                t=.01*k
                mask=valid if k>=25 else np.ones(3,bool)
                packet=DiagnosedPacket(t,t+.04,np.where(mask,tension,np.nan),mask,
                                       tuple('正常' if ok else '通道失效' for ok in mask))
                obs.observe(t+.04,t,state.ravel(),packet)
            a=np.array(obs.entries)[25:]
            used=a[:,2]==i+1
            err=a[used,3]-tension[i]
            rows.append(dict(试验='悬停信号',绳号=i+1,算法=kind.__name__,缺测帧数=len(a),
                            采纳帧数=int(used.sum()),辅助有效帧数=int(a[:,5].sum()),
                            采纳帧RMSE_牛=np.sqrt(np.mean(err**2)) if len(err) else None))
    return rows


if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    rows=bench()
    with (OUT/'力矩可辨识性与悬停信号.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        if r['绳号']==2 or r['试验']=='悬停信号':print(r)
