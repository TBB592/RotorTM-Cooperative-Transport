"""Checks and paired results for the directional feedback screens (diagnostic only)."""
import sys
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
import numpy as np
from accept_cone import project
from accept_damping import damp
from accept_trial import OUT,DATA,ROOT,digest
from accept_report import screen
from accept_summary import read,snapshot,save

def checks():
    rng=np.random.default_rng(253)
    limits=np.full(3,931.95)
    for _ in range(500):
        q=rng.standard_normal((3,3))
        q/=np.linalg.norm(q,axis=1,keepdims=True)
        dq=rng.standard_normal((3,3))
        n=np.roll(q,1,axis=0)
        z=rng.uniform(.5,.992,3)*limits
        r=np.minimum(z*np.tan(np.deg2rad(28.)),np.sqrt((.994*limits)**2-z**2))
        theta=rng.uniform(-np.pi,np.pi,3)
        a=rng.uniform(.85,1.,3)*r
        f=np.stack([a*np.cos(theta),a*np.sin(theta),z],axis=1)
        for mode in ('差动','独立'):
            d=damp(q,dq,n,5.,65.,mode)
            np.testing.assert_allclose(damp(q,np.zeros_like(q),q,5.,65.,mode),0.)
            step=project(f,d,limits)
            for u in (d,step):
                assert np.linalg.norm(u,axis=1).max()<=60.+1.e-9
                if mode=='差动': np.testing.assert_allclose(u.sum(axis=0),0.,atol=1.e-9)
            assert np.all(np.linalg.norm(f[:,:2]+step,axis=1)<=r+1.e-8)
            np.testing.assert_allclose(project(f,0.*d,limits),0.)
            if np.linalg.norm(step)<np.linalg.norm(d)-1.e-7:
                assert np.min(r-np.linalg.norm(f[:,:2]+step,axis=1))<1.e-7
    (OUT/'切向修正检查.txt').write_text('随机种子 253，500 组可行基点，两种模式均通过。无偏差无速度时无纠偏，纠偏不超过 60 N，差动修正三机水平和为零。投影后满足原倾角与合力包络，缩小时至少一机到达边界。仅检验附加函数。',encoding='utf8')

def report():
    screen()
    rows=read(OUT/'短段筛选.csv')
    selected=[]
    for r in rows:
        batch=r['批次']
        seed=int(r['风场'])
        if batch not in ('短段七','短段八'):continue
        p=ROOT.parent/r['原始记录']
        files=['accept_control.py','accept_segment.py','plan_box.py']
        if batch in ('短段七','短段八'):files+=['accept_damping.py']
        if batch=='短段八':files+=['accept_cone.py']
        for name in files:
            src=ROOT/('src/control' if name in ('accept_control.py','plan_box.py') else 'tools/experiments')/name
            assert digest(src)==digest(p/name),name
        v=np.loadtxt(p/'区间.csv',delimiter=',',skiprows=1,encoding='utf-8-sig')
        assert v[0,0]==127.
        np.testing.assert_allclose(v[:,1:3].max(axis=0),[float(r[k]) for k in ('位置峰值米','绳向峰值度')])
        ok=not r['停止'] and v[-1,0]>=161. and v[:,1].max()<=.5 and v[:,2].max()<=10. and v[:,3].min()>4.5 and v[:,5].max()<=45.
        selected.append(dict(风场=seed,策略='前导' if r['方案']=='前导' else ('直接' if batch=='短段七' else '受限')+r['方案'],
                       区间满足部分门槛=ok,末记录秒=v[-1,0],位置峰值米=v[:,1].max(),绳向峰值度=v[:,2].max(),
                       载荷倾角度=v[:,5].max(),最小机距米=v[:,3].min(),停止=r['停止'],原始记录=r['原始记录']))
    assert len(rows)==73 and len(selected)==len(set((r['风场'],r['策略']) for r in selected))==25
    save(OUT/'切向修正短段配对.csv',sorted(selected,key=lambda r:r['风场']))
    snapshot()

if __name__=='__main__':
    checks()
    report()
