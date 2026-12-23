"""Event order for fixed-clock evaluations. Read logged data only."""
from accept_trial import OUT, ROOT
from plan_grade_report import table, first_time, save
import csv
import numpy as np

def timeline(row):
    p=ROOT.parent/row['原始记录']
    x=table(p,'中文采样数据',[0,1,2,3,4,5,6,7])
    d=table(p,'控制误差诊断',[0,5,15,25])
    a=table(p,'执行器请求与实际',range(10))
    w=table(p,'分部气动',range(22))
    t=x[:,0]
    diff=x[:,1:4]-x[:,4:7]
    mag=np.linalg.norm(diff,axis=1)
    np.testing.assert_allclose(mag.max(),float(row['位置峰值米']))
    hit=first_time(t,mag>.5)
    ts=first_time(d[:,0],d[:,1:].max(axis=1)>10.)
    wind=first_time(w[:,0],np.linalg.norm(w[:,1:].reshape(-1,7,3),axis=2).max(axis=1)>.1)
    times=[v for v in (hit,ts) if v is not None]
    pivot=min(times) if times else t[np.argmax(mag)]
    ti=np.argmin(abs(t-pivot))
    ctl=a[:,0]-2.
    budget=float(row['控制上限牛'])
    win=(ctl>pivot-1.+1.e-7)&(ctl<=pivot+1.e-7)
    margin=budget-a[win,1:4]
    assert len(margin)==100
    line=d[(d[:,0]>pivot-1.+1.e-7)&(d[:,0]<=pivot+1.e-7),1:]
    return dict(风场=row['风场'],方案=row['方案'],预算=row['预算'],物理机号=row['机号'],
        任一部件遇风秒=wind,位置首次超限秒=hit,绳向首次超限秒=ts,
        事件='峰值未超限' if not times else '同时' if hit==ts else '位置' if pivot==hit else '绳向',
        事件秒=pivot,事件水平误差米=np.linalg.norm(diff[ti,:2]),事件高度误差米=diff[ti,2],
        事件载荷倾角度=x[ti,7],前一秒最小控制余量牛=margin.min(),
        前一秒触预算周期数=np.count_nonzero(margin.min(axis=1)<1.e-6),
        前一秒三机同时触预算周期数=np.count_nonzero(margin.max(axis=1)<1.e-6),
        前一秒请求执行差峰值牛=abs(a[win,1:4]-a[win,7:10]).max(),
        前一秒绳向峰值度=line.max(),峰值秒=t[np.argmax(mag)],末记录秒=t[-1],中止原因=row['中止原因'])

if __name__=='__main__':
    with (OUT/'完整闭环验收.csv').open(encoding='utf-8-sig') as f:
        rows=[timeline(r) for r in csv.DictReader(f)]
    assert len(rows)==16
    save(OUT/'首个跟踪超限.csv',rows)
