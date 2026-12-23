"""Release check only. Never update the baseline or enable weekly progression."""
import json,sys
from pathlib import Path
import numpy as np
from blind_grade_figures import read,verify,OUT,ROOT,DATA,PRIOR
from plan_timing import digest
from plan_grade_report import save,meta,table

def main():
    normal=verify()
    results=read(OUT/'盲降额与超期验收.csv')
    windows=read(OUT/'全部开发短段.csv')
    audit=[]
    seen=set()
    for r in results:
        level=int(r['实际档位'])
        seed=int(r['风场'])
        i=int(r['机号'])
        p=ROOT.parent/r['原始记录']
        exp=meta(p.parent,'验收设置')
        tag=(level,seed,i,r['调度'])
        assert tag not in seen
        seen.add(tag)
        with np.load(p.parent/'反馈与请求.npz') as z:
            a=z['command']
            clocks=z['sensor']
            if 'gate' in z:assert len(a)==len(z['gate'])
        assert len(a)>0
        log=table(p,'执行器请求与实际')
        assert len(log)==len(a)
        assert np.allclose(a[:,0],clocks[:len(a),0]-2.,rtol=0.,atol=1e-8)
        if level==100:continue
        cfg=meta(p,'初始参数与来源')
        assert cfg['研究实验配置']['未知扰动控制']['组']=='D'
        prior=meta(next((DATA.parent/PRIOR.name/'裕度'/f'{seed}_原预留_100_0').glob('第*')),'初始参数与来源')
        # Exactly two settings may differ from normal D.
        exp0=prior['研究实验配置']
        exp0['执行器']['可用推力比例']=[level/100. if j==i else 1. for j in (1,2,3)]
        exp0['未知扰动控制']['余量控制']['预留比例']={90:.101,85:.1501}[level]
        assert cfg['研究实验配置']==exp0
        assert np.allclose(a[:,2:5],log[:,1:4],atol=1.e-9,rtol=0.)
        assert np.max(a[:,2:5])<=931.95*level/100.
        budget=float(r['控制上限牛'])
        full=np.all(a[:,2:5]>=budget-1.e-6,axis=1)
        edge=np.diff(np.r_[0,full.astype(int),0])
        starts=np.where(edge==1)[0]
        ends=np.where(edge==-1)[0]
        if len(starts):
            k=np.argmax(ends-starts)
            span=(ends-starts)[k]*.01
            begin=a[starts[k],0]
        else:span=0.;begin=None
        e=table(p,'中文采样数据',range(7))
        err=e[:,1:4]-e[:,4:7]
        peak=np.linalg.norm(err,axis=1).argmax()
        audit.append(dict(风场=seed,衰减百分比=100-level,机号=i,相对基线仅变预算与物理上限=True,
              三机同时满预算最长连续秒=span,最长段起点秒=begin,误差峰值时刻秒=e[peak,0],
              同时刻水平误差米=np.linalg.norm(err[peak,:2]),同时刻有符号高度误差米=err[peak,2],
              指令数组摘要=exp['输入输出摘要'],轨迹摘要=digest(p/'中文采样数据.csv')))
    save(OUT/'预算与峰值分解.csv',audit)
    times=read(OUT/'计时复核.csv')
    fast=[r for r in times if r['批次']=='配对计时' and '数值核' in r['方案']]
    low=[r for r in results if int(r['实际档位'])<100]
    gated=[r for r in results if int(r['实际档位'])==100]
    expected={(g,s,i,'直通') for g in (90,85) for s,i in ((7241,1),(7241,2),(7241,3),(7247,3),(7249,2))}
    assert expected.issubset(seen)
    def passed(rows):return sum(r['轨迹约束通过']=='True' for r in rows)
    config=dict(十场原记录经复核=len(normal),降额运行数=len(low),降额通过数=passed(low),
        保持调度运行数=len(gated),保持调度轨迹通过数=passed(gated),
        开发短段数=len(windows),走完短段数=sum(r['走完短段']=='True' for r in windows),
        短段筛查通过数=sum(r['短段筛查通过']=='True' for r in windows),
        配对数值核周期数=sum(int(r['周期数']) for r in fast),
        配对数值核超期数=sum(int(r['超10毫秒数']) for r in fast),
        起运后配对数值核超期数=sum(int(r['起运后超期次数']) for r in fast))
    reasons=[]
    if not low or passed(low)!=len(low):reasons.append('单机降额没有全部通过轨迹和约束验收')
    if not gated or passed(gated)!=len(gated):reasons.append('保持调度轨迹未全部验证')
    if len(fast)!=3 or config['配对数值核超期数']:reasons.append('数值核回放未全部满足10毫秒截止时间')
    live=[r for r in gated if r['调度']=='加速计时']
    if not live or any(int(r['调度输入超期数']) for r in live):reasons.append('加速闭环未全部满足10毫秒截止时间')
    config.update(未通过项=reasons,结论='留在第五、六周' if reasons else '提交人工复核')
    print(config)
    (OUT/'阶段复核.json').write_text(json.dumps(config,ensure_ascii=False,indent=2),encoding='utf8')
    names=['blind_fast','blind_kernels','command_deadline','blind_reserve','blind_shape','blind_relative',
           'blind_lateral','blind_collective','blind_tangent']
    files=[ROOT/'src/control'/(name+'.py') for name in names]
    tools=['blind_grade_trial','blind_lift_bound','blind_grade_figures','blind_grade_audit','blind_grade_report',
           'blind_fast_timing','blind_kernel_timing','deadline_trial','blind_kernel_trial']
    files.extend(ROOT/'tools/experiments'/(name+'.py') for name in tools+[x+'_window' for x in names[3:]])
    files.append(ROOT/'tests/test_blind_grade.py')
    hashes={}
    for f in files:
        rel=f.relative_to(ROOT)
        copy=OUT/'代码快照'/rel
        copy.parent.mkdir(exist_ok=True,parents=True)
        if not copy.exists():copy.write_bytes(f.read_bytes())
        assert digest(copy)==digest(f)
        hashes[rel.as_posix()]=digest(f)
    manifest=dict(基线=PRIOR.name,冻结配置摘要=digest(PRIOR/'整程配置.json'),
        代码=hashes,运行环境=sys.version,执行器复核表摘要=digest(OUT/'盲降额与超期验收.csv'),
        工况=[meta(p.parent,'验收设置') for p in sorted(DATA.rglob('验收设置.json'))],
        短段=[dict(风场=r['风场'],方法=r['方案'],批次=r['批次'],记录=r['记录']) for r in windows])
    (OUT/'配置清单.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf8')

if __name__=='__main__':main()
