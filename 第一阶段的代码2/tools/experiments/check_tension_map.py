"""Offline numerical differentiation on archived physical states, never in flight code."""
from pathlib import Path
import sys
import csv
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
import project_paths
from cable_damping import tension_map
from synchronous_transport import load_parameters,UpstreamPlant,assemble_feedback
from force_measurements import SimulatedLoadCells


def compare(state,base,plant,p,u,h=.5):
    pl,qd=assemble_feedback(state,p,[np.zeros(3) for _ in range(4)])
    q=-np.array([qd[i]['xi'].ravel() for i in range(3)])
    z=np.array([qd[i]['rot'][:,2] for i in range(3)])
    R=pl['rot']
    J,_=tension_map(q,z,p.rho_vec_list.T@R.T,p.mass,R@np.linalg.inv(p.I)@R.T,
                    np.array([a.mass for a in u]))
    cells=SimulatedLoadCells()
    def sample(d):
        plant.state=state.copy()
        plant.model.uav_F=base+d
        return np.sum(cells.sample(plant,0.).forces*q,axis=1)
    numeric=np.column_stack([(sample(d)-sample(-d))/(2*h) for d in h*np.eye(3)])
    return np.max(abs(numeric-J)),np.linalg.norm(numeric-J)/np.linalg.norm(numeric)


def main():
    p,u=load_parameters(ROOT/'参数设置/重载张开队形研究配置/profile.json')
    plant=UpstreamPlant(p,u)
    archived=next((ROOT.parent/'数据/05_其他实验/未知扰动/风廊').glob('第0003次*/中文采样数据.csv'))
    with archived.open(encoding='utf-8-sig') as f:
        x=np.loadtxt(f,delimiter=',',skiprows=1)
    with (archived.parent/'原生物理状态.csv').open(encoding='utf-8-sig') as f:
        native=np.loadtxt(f,delimiter=',',skiprows=1,usecols=range(54))
    native=native[native[:,0]>=0]
    np.testing.assert_allclose(native[:,0],x[:,0],atol=1e-9)
    samples=np.unique(np.r_[np.arange(0,len(x),40),np.flatnonzero((x[:,0]>=122)&(x[:,0]<=136))])
    output=ROOT.parent/'报告/阶段核验_20261214/原生张力映射差分.csv'
    errors=[]
    with output.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow(['任务时刻_秒','载荷倾角_度','原生单项绝对差最大值','相对Frobenius误差'])
        for k in samples:
            r=x[k]
            # Archived actual state only. Use the same external input on both sides
            # of the difference (zero here), so its affine contribution cancels.
            state=native[k,2:54].copy()
            base=r[[31,49,67]]
            e,rel=compare(state,base,plant,p,u)
            w.writerow([r[0],r[7],e,rel])
            errors.append(e)
    print('frames',len(errors),'peak',max(errors))
    if not np.all(np.array(errors)<1.e-7):
        raise RuntimeError('张力推力映射未通过验证')


if __name__=='__main__':
    main()
