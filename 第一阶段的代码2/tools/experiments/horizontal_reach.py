"""Conditional impulse mismatch floor for the recorded E17 compensation slew."""
from horizontal_report import OUT,save
import csv
import numpy as np


def mismatch(air,initial,width,rate):
    """Frozen load history, free terminal value, fixed initial command."""
    raw=np.linalg.norm(air-width*initial)
    bound=.5*rate*width**2
    return raw,bound,max(0.,raw-bound)


if __name__=='__main__':
    rows=[]
    for r in csv.DictReader((OUT/'原生验收.csv').open(encoding='utf-8-sig')):
        a=np.loadtxt(OUT/(r['试验']+'受力.csv'),encoding='utf-8-sig',delimiter=',',skiprows=1)
        for event in ('首超半米秒','峰值时刻秒'):
            if not r[event]:continue
            t=float(r[event])
            for width in (.5,1.,2.):
                f=a[(a[:,0]>=t-width-1.e-6)&(a[:,0]<=t+1.e-6)]
                if len(f)!=int(20*width)+1:continue
                air=np.trapezoid(f[:,1:3],dx=.05,axis=0)
                actual=np.trapezoid(f[:,7:9],dx=.05,axis=0)
                raw,bound,gap=mismatch(air,f[0,7:9],width,60.)
                assert np.linalg.norm(air-actual)>=gap-1.e-5
                rows.append(dict(试验=r['试验'],事件=event,时刻秒=t,窗口秒=width,
                    相对起始恒值所需冲量牛秒=raw,限速最多修正牛秒=bound,
                    固定外力及起始补偿的残差下界牛秒=gap,记录残差模牛秒=np.linalg.norm(air-actual)))
    save('补偿变化率诊断.csv',rows)
