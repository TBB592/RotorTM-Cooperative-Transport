"""Post-flight scalar reachability of the peak error in a local two-mass model.

Future logs enter only this diagnostic, never the control process.
"""
import argparse
import csv
from functools import lru_cache
from pathlib import Path
import numpy as np
from scipy.signal import cont2discrete
from scipy.optimize import linprog
from scipy.sparse import diags

import centroid_report as report

DT=.01


@lru_cache(None)
def kernel(stiffness,damping,bandwidth,count):
    """Incremental response to a 10 ms common attitude-force command, per aircraft.

    States: box position, box velocity, relative displacement, UAV centroid
    velocity, realized horizontal thrust and thrust rate, on one inertial axis.
    """
    A=np.zeros((6,6))
    B=np.zeros((6,1))
    A[0,1]=1.
    A[1,1]=-damping/45.
    A[1,2]=stiffness/45.
    A[2,1]=-1.
    A[2,3]=1.
    A[3,2]=-stiffness/195.
    A[3,3]=-8./195.
    if bandwidth:
        A[3,4]=3./195.
        A[4,5]=1.
        A[5,4]=-bandwidth**2
        A[5,5]=-2.*bandwidth
        B[5,0]=bandwidth**2
    else:
        B[3,0]=3./195.
    Ad,Bd,*_=cont2discrete((A,B,np.eye(6),np.zeros((6,1))),DT)
    result=np.empty(count)
    state=Bd[:,0]
    for k in range(count):
        result[k]=state[0]
        state=Ad@state
    return result


def best_reduction(commands,k,n,response,cap,rate=410.):
    # commands are the actual projected references, not actuator truth.
    # Earliest allowed change is k-n; the event at k cannot change itself.
    h=response[:n][::-1]
    orig=commands[k-n:k]
    start=commands[k-n-1]
    if (h>=0.).all():
        opt=start-rate*DT*np.arange(1,n+1)
        if cap is not None:opt=np.maximum(-cap,opt)
        return float(h@(orig-opt))
    # For an oscillatory response the one-sided formula is invalid.
    D=diags([np.ones(n),-np.ones(n-1)],[0,-1],shape=(n,n))
    b=np.zeros(n)
    b[0]=start
    from scipy.sparse import vstack
    res=linprog(h,A_ub=vstack([D,-D]),b_ub=rate*DT+np.r_[b,-b],
                bounds=(None,None) if cap is None else (-cap,cap),method='highs')
    if not res.success:raise ValueError(res.message)
    return float(h@orig-res.fun)


def first_lead(commands,k,need,params,cap):
    n=min(k-1,400)
    response=kernel(*params,n)
    if need<=0:return 0.
    if best_reduction(commands,k,n,response,cap)<need:return None
    lo=0
    hi=n
    while hi-lo>1:
        mid=(hi+lo)//2
        if best_reduction(commands,k,mid,response,cap)>=need:hi=mid
        else:lo=mid
    return hi*DT


def run(p):
    def tab(n):
        return np.loadtxt(p/(n+'.csv'),delimiter=',',skiprows=1,encoding='utf-8-sig')
    s=tab('中文采样数据')
    m=tab('冲量与支撑分配')
    v=m[:,15:21].reshape(-1,3,2).mean(axis=1)
    assert np.max(np.linalg.norm(np.diff(v,axis=0),axis=1))<=4.100001
    err=s[:,1:4]-s[:,4:7]
    j=np.argmax(np.linalg.norm(err,axis=1))
    k=int(round((s[j,0]+2.)/DT))
    assert abs(m[k,0]-s[j,0])<1.e-7
    norm=np.linalg.norm(err[j,:2])
    cmds=v@(err[j,:2]/max(norm,1.e-9))
    # Use the measured peak as a diagnostic envelope only. This does not
    # set an actuator or controller limit, and the rate-only case omits it.
    cap=max(90.,np.linalg.norm(v,axis=1).max())
    need=max(0.,norm-.5)
    return dict(峰值时刻秒=s[j,0],水平误差米=norm,至少需减米=need,日志指令包络牛=cap,
                名义模型最短提前秒=first_lead(cmds,k,need,(90.,24.,7.),cap),
                只限变化率提前秒=first_lead(cmds,k,need,(90.,24.,7.),None),
                瞬时姿态提前秒=first_lead(cmds,k,need,(90.,24.,0.),cap),
                快响应提前秒=first_lead(cmds,k,need,(115.,18.,9.),cap),
                慢响应提前秒=first_lead(cmds,k,need,(70.,30.,5.),cap),
                **{f'提前{n*10}毫秒最多减米':best_reduction(cmds,k,n,kernel(90.,24.,7.,400),cap)
                   for n in (10,50,100,150,200)})


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--prefix',default='')
    prefix=parser.parse_args().prefix
    if prefix:
        if not prefix.isalnum():raise ValueError('批次前缀非法')
        report.OUT=report.OUT/('复核'+prefix)
    with (report.OUT/'逐次验收.csv').open(encoding='utf-8-sig') as f:
        rows=[dict(方案=r['方案'],种子=r['风场种子'],**run(report.ROOT.parent/r['原始记录']))
              for r in csv.DictReader(f)]
    report.save('峰值响应诊断.csv',rows)


if __name__=='__main__':main()
