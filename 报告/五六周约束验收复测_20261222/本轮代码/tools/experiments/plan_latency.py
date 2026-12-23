"""Instrumented diagnostic under batch load, not a single-process benchmark."""
import gc
import sys
import time
import platform
from contextlib import ExitStack
from unittest.mock import patch
import numpy as np
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
from plan_grade import OUT,DATA
from plan_allocation_evidence import save
import plan_timing as replay
import spread_formation as spread
import synchronous_transport as st

def measure(x,solver):
    fields=['状态滤波','状态组装','载荷控制','内力展开','悬停构型','目标分配','姿态控制','垃圾回收','线程CPU']
    extra=np.zeros((len(x),len(fields)))
    counter=[-1]
    inside=[False]  # Charge nested calls only to the outermost timed section.
    original=replay.build
    timer=time.perf_counter_ns
    collecting=[None]
    def trigger(phase,_):
        if phase=='start':
            collecting[0]=timer()
        elif collecting[0] is not None and counter[0]>=0:
            extra[counter[0],7]+=timer()-collecting[0]
            collecting[0]=None
    with ExitStack() as stack:
        def wrap(owner,name,channel):
            f=getattr(owner,name)
            def timed(*args,**kwargs):
                if counter[0]<0 or inside[0]:return f(*args,**kwargs)
                start=timer()
                inside[0]=True
                try:
                    ans=f(*args,**kwargs)
                finally:
                    inside[0]=False
                extra[counter[0],channel]+=timer()-start
                return ans
            stack.enter_context(patch.object(owner,name,timed))
        def build():
            policy,route,team,sensor=original()
            start=route.advance
            cmd=policy.command
            def advance(*args):
                counter[0]+=1
                return start(*args)
            def command(*args):
                c=time.thread_time_ns()
                ans=cmd(*args)
                extra[counter[0],8]=time.thread_time_ns()-c
                return ans
            policy.command=command
            route.advance=advance
            wrap(policy.filter,'update',0)
            wrap(st,'assemble_feedback',1)
            wrap(policy.controllers[0],'cooperative_suspended_payload_controller',2)
            wrap(spread,'spread_forces',3)
            wrap(spread,'hover_configuration',4)
            wrap(team,'mu',5)
            for c in policy.controllers:wrap(c,'quadrotor_attitude_controller',6)
            gc.callbacks.append(trigger)
            stack.callback(gc.callbacks.remove,trigger)
            return policy,route,team,sensor
        stack.enter_context(patch.object(replay,'build',build))
        a,u=replay.measure(x,solver)
    assert counter[0]+1==len(x)
    return a,u,extra/1.e6,fields

def run(tag):
    if not tag.isalnum():raise ValueError(tag)
    x,y,_=replay.read_inputs('单进程计时输入')
    dest=DATA/tag
    dest.mkdir(parents=True,exist_ok=False)
    (dest/'计时环境.txt').write_text(platform.platform()+'\n'+sys.version+'\n'+str(time.get_clock_info('thread_time')),encoding='utf8')
    rows=[]
    for solver in ('候选','原解'):
        measure(x[:30],solver)
        a,u,z,names=measure(x,solver)
        np.testing.assert_allclose(u,y[:,2:],rtol=0.,atol=1.e-8)
        header=['任务秒','控制段','参考','观测','指令','约束分配','末级余量','未单列指令时间',*names]
        rest=a[:,10]-a[:,4]-a[:,7]-z[:,:7].sum(axis=1)
        assert rest.min()>-1.e-3
        matrix=np.column_stack([a[:,[0,1,2,3,10,4,7]],rest,z])
        np.savetxt(dest/(solver+'.csv'),matrix,header=','.join(header),fmt='%.10g',delimiter=',',comments='',encoding='utf-8-sig')
        k=int(a[:,1].argmax())
        cols=[5,6,7,*range(8,15)]
        rows.append(dict(算法=solver,周期数=len(x),对照最大差=np.max(abs(u-y[:,2:])),
            控制平均毫秒=a[:,1].mean(),控制P99毫秒=np.percentile(a[:,1],99),超10毫秒数=np.sum(a[:,1]>10.),
            最长周期任务秒=a[k,0],最长周期毫秒=a[k,1],最长周期垃圾回收毫秒=z[k,7],
            最长周期主要环节=header[cols[int(matrix[k,cols].argmax())]],
            最长周期主要环节毫秒=max(matrix[k,cols]),回收超10毫秒数=np.sum(z[:,7]>10.),
            指令累计线程CPU秒=z[:,8].sum()/1000.,指令累计实耗秒=a[:,10].sum()/1000.))
        print(rows[-1],flush=True)
        save(OUT/(tag+'分段计时.csv'),rows)

if __name__=='__main__':run(sys.argv[1])
