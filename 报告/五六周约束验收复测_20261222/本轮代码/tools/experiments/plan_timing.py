"""Single-process replay of actual D measurements, not a replacement simulation."""
import argparse
import csv
import hashlib
import json
import platform
import sys
from pathlib import Path
from time import perf_counter as tick
from unittest.mock import patch
import numpy as np
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
from plan_allocation_trial import ROOT,DATA,spec

NAME='五六周固定分配十场_20261222'
OUT=ROOT.parent/'报告'/NAME
STORE=ROOT.parent/'数据/05_其他实验'/NAME

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build():
    import synchronous_transport as st
    from research_experiment import apply_experiment,configure_bandwidth,configure_outer_bandwidth
    from profile_selection import profile_pair
    from mountain_profile import configure_case,flight_sensor
    from mountain_mission import make_mountain_mission
    from blind_transport import Route
    from equilibrium import EquilibriumTeam
    job,_=spec(7246,'D')
    exp=job.case_config
    actual,profile=profile_pair(estimated=None,truth=None)
    pp,pu=st.load_parameters(actual)
    cp,cu=st.load_parameters(profile)
    apply_experiment(pp,pu,cp,cu,exp)
    configure_bandwidth(cu,exp['控制带宽'])
    configure_outer_bandwidth(cp,exp['控制带宽'])
    policy=st.ControlPolicy(job.controller,cp,cu,delayed=True,local_imu=True)
    policy.integral.gain=float(exp['控制带宽']['积分增益_每三次方秒'])
    policy.filter=st.DelayedStateFilter(local_imu=True,attitude_prediction=exp['延迟姿态预测'])
    configure_case(exp,actual,profile,pp,pu,cp,cu,policy)
    sensor=flight_sensor(exp,policy,job.seed)
    task=json.loads((ROOT/'参数设置/运输任务/山地圆柱运输任务.json').read_text(encoding='utf8'))
    # Only the sampled path survives in Route. No weather, fault, or future observations.
    original,_=make_mountain_mission(task)
    b=exp['未知扰动控制']
    mission=Route(original,b['参考秒'])
    team=EquilibriumTeam(mission,cp,cu,b)
    policy.preview=team
    return policy,mission,team,sensor


def read_inputs(batch):
    p=DATA/batch/'7246_D_正常测力'
    meta=json.loads((p/'采集说明.json').read_text(encoding='utf8'))
    source=p/'反馈与请求.npz'
    assert digest(source)==meta['输入输出SHA256']
    files,=[*p.glob('第*')]
    ref,=[*(DATA/'首批'/'7246_D_正常测力').glob('第*')]
    for name in ('中文采样数据.csv','执行器请求与实际.csv'):
        if digest(files/name)!=digest(ref/name):
            raise ValueError('采集与首批记录不一致 '+name)
    for name,sha in json.loads((p/'运行配置.json').read_text(encoding='utf8'))['代码'].items():
        assert digest(p/'试验代码'/name)==sha
    cfg=json.loads((files/'初始参数与来源.json').read_text(encoding='utf-8-sig'))
    assert cfg['研究实验配置']==spec(7246,'D')[0].case_config
    with np.load(source) as a:
        inp,cmd=a['sensor'],a['command']
    assert inp.shape==(25301,59) and cmd.shape==(25301,23)
    np.testing.assert_array_equal(inp[:,0],np.arange(len(inp))*.01)
    np.testing.assert_array_equal(cmd[:,0],inp[:,0]-2.)
    np.testing.assert_allclose(inp[:,1],np.maximum(inp[:,0]-.04,0.),atol=1.e-8,rtol=0.)
    assert np.isnan(inp[:4,54:]).all() and np.isfinite(inp[4:]).all()
    np.testing.assert_allclose(inp[4:,54],inp[4:,1],atol=1.e-8,rtol=0.)
    np.testing.assert_allclose(inp[4:,55],inp[4:,0],atol=1.e-8,rtol=0.)
    actuator=np.loadtxt(files/'执行器请求与实际.csv',delimiter=',',skiprows=1)
    np.testing.assert_array_equal(actuator[:,1:4],actuator[:,4:7])
    np.testing.assert_array_equal(actuator[:,10:19],actuator[:,19:28])
    np.testing.assert_array_equal(cmd[:,2:14],actuator[:,[1,2,3,*range(10,19)]])
    return inp,cmd,meta


def measure(inputs,solver):
    from axial_cells import DiagnosedPacket
    import native_inner_force as inner
    from plan_box import solve_three
    policy,route,team,_=build()
    n=len(inputs)
    records=np.zeros((n,12))
    requests=np.zeros((n,21))
    original=inner.small_box_least_squares
    solve=solve_three if solver=='候选' else original
    oldbudget=team.tracker.attitude_budget
    oldreserve=team.tracker.apply
    oldrefine=team.refine
    def box(*args):
        t0=tick()
        ans=solve(*args)
        rec[5]+=tick()-t0
        rec[8]=1.
        rec[9]=ans[1] if solver=='候选' else 27.
        return ans
    def section(fn,index):
        def tracked(*args):
            t0=tick()
            ans=fn(*args)
            rec[index]=tick()-t0
            return ans
        return tracked
    team.tracker.attitude_budget=section(oldbudget,6)
    team.tracker.apply=section(oldreserve,7)
    team.refine=section(oldrefine,4)
    with patch.object(inner,'small_box_least_squares',box):
        for step,row in enumerate(inputs):
            clock,stamp=row[:2]
            state=row[2:54].copy()
            packet=None if step<4 else DiagnosedPacket(row[54],row[55],row[56:59],np.ones(3,bool),('正常',)*3)
            t=clock-2.
            policy.filter.delay=clock-stamp
            rec=records[step]
            rec[0]=t
            t0=tick()
            route.advance(t,team.goal)
            t1=tick()
            team.obs.observe(clock,stamp,state,packet)
            t2=tick()
            force,moment=policy.command(state,route,t,step,None)
            t3=tick()
            team.record(t,force,moment,t3-t0)
            t4=tick()
            rec[1:4]=t3-t0,t1-t0,t2-t1
            rec[10]=t3-t2
            rec[11]=t4-t0
            requests[step,:3]=force
            requests[step,3:12]=moment.ravel()
            requests[step,12:]=policy.last_mu.ravel()
    records[:,[1,2,3,4,5,6,7,10,11]]*=1000.
    return records,requests


def run(batch,tag):
    if not batch.isalnum() or not tag.isalnum():raise ValueError('批次名无效')
    x,y,meta=read_inputs(batch)
    dest=STORE/tag
    dest.mkdir(parents=True,exist_ok=False)
    out=OUT/tag
    out.mkdir(parents=True,exist_ok=False)
    src=[Path(__file__),ROOT/'src/control/plan_box.py',ROOT/'tools/experiments/plan_capture.py']
    meta.update(python=sys.version,系统=platform.platform(),源批次=batch,代码={p.name:digest(p) for p in src})
    for p in src:(dest/p.name).write_bytes(p.read_bytes())
    (dest/'参数与摘要.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf8')
    rows=[]
    for solver in ('原解','候选'):
        # Warm imports and linear algebra without using any test-batch answers.
        measure(x[:30],solver)
        a,u=measure(x,solver)
        np.savez(dest/(solver+'指令.npz'),request=u)
        np.savetxt(dest/(solver+'耗时.csv'),a,delimiter=',',fmt='%.9g',encoding='utf-8-sig',comments='',
            header='任务秒,控制段毫秒,参考毫秒,观测毫秒,分配含预算毫秒,边界求解毫秒,姿态预算毫秒,末级余量毫秒,边界求解调用,检查面数或回退,指令毫秒,含记录毫秒')
        diff=abs(u-y[:,2:])
        err=diff.max(axis=0)
        calls=a[:,8]>.5
        assert calls.any()
        summary=dict(算法=solver,周期数=len(a),平均毫秒=a[:,1].mean(),P99毫秒=np.percentile(a[:,1],99),
            最长毫秒=a[:,1].max(),超10毫秒数=int((a[:,1]>10.).sum()),含记录超10毫秒数=int((a[:,11]>10.).sum()),
            边界调用数=int(calls.sum()),边界周期超时数=int(np.sum(calls&(a[:,1]>10.))),
            边界求解均值毫秒=a[calls,5].mean(),边界求解P99毫秒=np.percentile(a[calls,5],99),
            姿态预算均值毫秒=a[:,6].mean(),分配含预算均值毫秒=a[:,4].mean(),枚举27面次数=int((a[:,9]==27.).sum()),
            对照推力最大差牛=max(err[:3]),对照力矩最大差牛米=max(err[3:12]),对照目标绳力分量最大差牛=max(err[12:]))
        print(summary,flush=True)
        rows.append(summary)
        with (out/'单进程计时.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.DictWriter(f,fieldnames=summary.keys())
            w.writeheader()
            w.writerows(rows)
        np.testing.assert_allclose(u,y[:,2:],atol=1.e-8,rtol=0.)


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--batch',default='单进程计时输入')
    ap.add_argument('--tag',default='单进程')
    args=ap.parse_args()
    run(args.batch,args.tag)
