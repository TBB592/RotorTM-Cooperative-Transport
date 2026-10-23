import os
from pathlib import Path
import sys,json,numpy as np
root=Path(__file__).resolve().parents[2];out=Path(os.environ.get('ROTORTM_DATA_ROOT',root.parent/'data'))/'历史实验记录/第一阶段验证'
sys.path.insert(0,str(root/'rotor_tm_sim/src/rotor_tm_sim'))
from flexible_cables import rotations
rho=np.array([[-.154,-.267,.01125],[.3083,0,.01125],[-.154,.267,.01125]])
results=[]
for case in ['ideal_baseline','hybrid_open','hybrid_feedback']:
 for repeat in [1,2]:
  a=np.genfromtxt(out/case/f'run{repeat}/trajectory.csv',delimiter=',',names=True,dtype=None,encoding='utf-8');a=a[(a['phase']=='hover')&(a['t']>=17)]
  total=np.zeros((len(a),3))
  for i in [1,2,3]:
   R=rotations(np.column_stack([a[f'uav{i}_{k}'] for k in ['qw','qx','qy','qz']]))
   total+=a[f'uav{i}_thrust'][:,None]*R[:,:,2]
  mass=1.028 if case=='ideal_baseline' else 1.046
  result={'case':case,'repeat':repeat,'system_weight_N':mass*9.81,'mean_total_thrust_vertical_N':float(total[:,2].mean()),'system_force_balance_residual_mean_N':float(np.linalg.norm(total.mean(0)-[0,0,mass*9.81]))}
  if case!='ideal_baseline':
   R=rotations(np.column_stack([a['p_'+k] for k in ['qw','qx','qy','qz']]))
   rotated=np.einsum('nij,kj->nki',R,rho);pos=np.column_stack([a['p_'+k] for k in ['x','y','z']]);anchors=pos[:,None,:]+rotated
   u=np.stack([np.column_stack([a[f'uav{i}_{k}'] for k in ['x','y','z']]) for i in [1,2,3]],axis=1)
   dirs=u-anchors;dirs/=np.linalg.norm(dirs,axis=2,keepdims=True);T=np.column_stack([a[f'T_bottom{i}'] for i in [1,2,3]]);F=T[:,:,None]*dirs
   result.update(payload_weight_with_endpoint_mass_N=.287*9.81,mean_tensions_N=T.mean(0).tolist(),payload_force_balance_residual_mean_N=float(np.linalg.norm(F.sum(1).mean(0)-[0,0,.287*9.81])),payload_moment_residual_mean_Nm=float(np.linalg.norm(np.cross(rotated,F).sum(1).mean(0))))
  result['pass']=result['system_force_balance_residual_mean_N']<.03 and result.get('payload_force_balance_residual_mean_N',0)<.03 and result.get('payload_moment_residual_mean_Nm',0)<.001
  results.append(result)
(out/'仿真悬停受力检查.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
if not all(x['pass'] for x in results):raise RuntimeError('Hover balance checks failed')
print('All simulation hover-force checks passed.')