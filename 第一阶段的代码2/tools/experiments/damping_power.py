"""Post-run local comparison at the same logged state; no trajectory counterfactual."""
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
import project_paths
from stage_audit import BASE,OUT,matrix,write
from cable_damping import tension_map
from mountain_profile import independent_parameters


def estimate(folder):
    x=matrix(folder,'原生物理状态',range(54))
    ref=matrix(folder,'中文采样数据')
    u=matrix(folder,'执行器请求与实际')
    d=matrix(folder,'差动阻尼',[0,3,4,5,6,7,8,13])
    np.testing.assert_allclose(d[:len(u),0]+2,u[:,0],atol=1e-8)
    p,vehicles=independent_parameters(ROOT/'参数设置/重载张开队形研究配置/profile.json')
    caps=np.array([v.maxF for v in vehicles])
    masses=np.array([v.mass for v in vehicles])
    inverse=np.linalg.inv(p.I)
    # First sample comes from the same equilibrium and has zero differential input.
    np.testing.assert_allclose(d[0,4:7],0.)
    no_delta=np.empty_like(u[:,7:10])
    no_delta[0]=u[0,7:10]
    target=np.clip(d[:len(u),1:4],0.,caps)
    for i in range(1,len(u)):
        no_delta[i]=no_delta[i-1]+np.clip((1.-np.exp(-.01/.05))*(target[i]-no_delta[i-1]),-30.,30.)
    difference=u[:,7:10]-no_delta
    x=x[x[:,0]>=0]
    np.testing.assert_allclose(x[:,0],ref[:,0],atol=1.e-7)
    values=[]
    for row,r in zip(x,ref):
        j=round(row[1]/.01)
        if j>=len(difference):
            break
        bodies=row[2:].reshape(4,13)
        rot=Rotation.from_quat(bodies[:,[7,8,9,6]]).as_matrix()
        R=rot[0]
        arms=p.rho_vec_list.T@R.T
        q=bodies[1:,:3]-bodies[0,:3]-arms
        q/=np.linalg.norm(q,axis=1)[:,None]
        J,moment=tension_map(q,rot[1:,:,2],arms,p.mass,R@inverse@R.T,masses)
        dg=J@difference[j]
        v=q@(bodies[0,3:6]-r[15:18])+moment@(R@bodies[0,10:13])
        values.append((row[0],d[j,7],v@dg,q[:,2]@dg))
    a=np.asarray(values)
    np.savetxt(OUT/(folder.parent.name+'_局部功率.csv'),a,delimiter=',',encoding='utf-8-sig',comments='',
               header='任务时间_秒,预测增量功率_瓦,滞后后局部增量功率_瓦,滞后后局部竖向增量_牛')
    return dict(工况=folder.parent.name,有效帧=len(a),预测正功率帧数=int(sum(a[:,1]>1e-7)),
                滞后后正功率帧数=int(sum(a[:,2]>1e-7)),滞后后正功率峰值_瓦=max(0.,max(a[:,2])),
                滞后后负功率峰值_瓦=min(0.,min(a[:,2])),滞后后竖向增量绝对峰值_牛=max(abs(a[:,3])),
                滞后后局部功率积分_焦=float(np.sum(a[:-1,2]*np.diff(a[:,0]))))


if __name__=='__main__':
    entries=[estimate(f.parent) for f in sorted(BASE.glob('E4*/第0001次*/差动阻尼.csv'))]
    if entries:
        write('局部功率核查.csv',entries)
        for r in entries:
            print(r)
