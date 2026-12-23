"""One bounded replay. Keep memory-policy experiments out of the flight loop."""
import gc
import sys
import time
import os
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
import psutil
import numpy as np
from plan_latency import measure, replay, DATA, OUT, save

def run(tag):
    if not tag.isalnum():raise ValueError(tag)
    x,y,_=replay.read_inputs('单进程计时输入')
    path=DATA/tag
    path.mkdir(exist_ok=False,parents=True)
    proc=psutil.Process(os.getpid())
    records=[]
    for defer in (True,False):
        measure(x[:30],'候选')
        gc.collect()
        start=proc.memory_info().rss
        enabled=gc.isenabled()
        if not enabled:raise RuntimeError('expected ordinary GC at baseline')
        try:
            if defer:gc.disable()
            a,u,z,names=measure(x,'候选')
            end=proc.memory_info().rss
        finally:
            if enabled:gc.enable()
        tic=time.perf_counter()
        count=gc.collect()
        after=(time.perf_counter()-tic)*1000.
        np.testing.assert_allclose(u,y[:,2:],rtol=0.,atol=1.e-8)
        method='延后回收' if defer else '自动回收'
        if defer:assert not z[:,7].any()
        np.savetxt(path/(method+'.csv'),np.column_stack([a[:,0],a[:,1],z[:,7],z[:,8]]),
            header='任务秒,控制毫秒,回收重叠毫秒,指令线程CPU毫秒',delimiter=',',comments='',encoding='utf-8-sig')
        records.append(dict(策略=method,周期数=len(x),指令最大差=abs(u-y[:,2:]).max(),
             平均毫秒=a[:,1].mean(),P99毫秒=np.percentile(a[:,1],99),最长毫秒=a[:,1].max(),
             超10毫秒次数=(a[:,1]>10.).sum(),回收重叠最大毫秒=z[:,7].max(),
             回收重叠超10毫秒次数=(z[:,7]>10.).sum(),最大控制周期内回收毫秒=z[a[:,1].argmax(),7],
             进程工作集变化MiB=(end-start)/2**20,结束后回收耗时毫秒=after,结束后清理数量=count))
        print(records[-1],flush=True)
        save(OUT/(tag+'计时.csv'),records)
        del a,u,z

if __name__=='__main__':run(sys.argv[1])
