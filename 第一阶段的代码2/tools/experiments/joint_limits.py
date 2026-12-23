"""Postflight per-vehicle capacity limits and timing (not controller inputs)."""
from joint_segment import ROOT,OUT
from plan_grade_report import save,table
from joint_figures import read
import numpy as np

def main():
    limits=[]
    deadlines=[]
    totals=[]
    for r in read(OUT/'原生验收.csv'):
        if r['实际档位']!='100':continue
        p=ROOT.parent/r['原始记录']
        a=table(p,'执行器请求与实际')
        for i in range(1,4):
            peak=a[:,i].max()
            limits.append(dict(风场=r['风场'],飞机=i,请求峰值牛=peak,所需最小能力百分比=100.*peak/931.95,
                        首次峰值秒=a[np.argmax(a[:,i]),0]-2.,与九成上限差牛=peak-.9*931.95,
                        与八五成上限差牛=peak-.85*931.95))
        t=table(p,'未知扰动反馈',[0,26])
        for sec,dt in t[t[:,1]>.01]:
            deadlines.append(dict(风场=r['风场'],任务秒=sec,耗时毫秒=dt*1000))
    assert len(limits)==30
    save(OUT/'逐机能力需求.csv',limits)
    save(OUT/'并发超时明细.csv',deadlines)
    for p in sorted(OUT.rglob('*汇总.csv')):
        if not p.name.startswith('裕度_7246_'):continue
        a=np.loadtxt(p.with_name(p.name.replace('汇总','')),delimiter=',',skiprows=1)
        late=a[:,1]>10.
        r=read(p)[0]
        assert int(r['超10毫秒数'])==int(late.sum())
        totals.append(dict(运行=p.relative_to(OUT).as_posix(),**r,超时周期最慢边界求解毫秒=a[late,5].max() if late.any() else None,枚举回退次数=(a[:,9]==27).sum()))
    save(OUT/'控制器回放对照.csv',totals)
    print(len(limits),len(deadlines),len(totals),min(r['所需最小能力百分比'] for r in limits))
if __name__=='__main__':main()
