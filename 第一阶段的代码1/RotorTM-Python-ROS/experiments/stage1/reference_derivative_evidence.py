import sys,json,importlib.util,contextlib,io
from pathlib import Path
import numpy as np
root=Path(__file__).resolve().parents[2];out=root.parent.parent/'数据/历史实验记录/圆周稳定性修复';live=root/'rotor_tm_traj/traj';sys.path.insert(0,str(live))
def load(name,path):
 s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m.traj()
old=load('old_reference',out/'before/trajectory_source.py');new=load('new_reference',live/'traj.py')
with contextlib.redirect_stdout(io.StringIO()):
 for q in [old,new]:q.circle(0,np.array([0.,0.,1.]),1.,10.,10.)
def sample(q,t):
 q.circle(t);return {k:np.asarray(v).reshape(-1).copy() for k,v in q.state_struct.items()}
rows=[]
for t in np.linspace(.01,25.99,261):
 before=sample(old,t);after=sample(new,t);h=1e-4
 dv=(sample(new,t+h)['vel_des']-sample(new,t-h)['vel_des'])/(2*h)
 rows.append([t,np.linalg.norm(before['pos_des']-after['pos_des']),np.linalg.norm(before['vel_des']-after['vel_des']),np.linalg.norm(before['acc_des']-dv),np.linalg.norm(after['acc_des']-dv)])
a=np.array(rows)
result={'max_reference_position_change_m':float(a[:,1].max()),'max_reference_velocity_change_m_s':float(a[:,2].max()),'max_acceleration_inconsistency_before_m_s2':float(a[:,3].max()),'max_acceleration_inconsistency_after_m_s2':float(a[:,4].max()),'radius_m':1,'period_s':10,'cruise_s':10,'ramp_s':8,'test':'central difference of reference velocity, h=1e-4 s'}
(out/'轨迹导数检查.json').write_text(json.dumps(result,indent=2));np.savetxt(out/'reference_derivatives.csv',a,delimiter=',',header='t,position_change,velocity_change,acceleration_error_before,acceleration_error_after',comments='');print(result)
assert result['max_reference_position_change_m']==0
assert result['max_reference_velocity_change_m_s']==0
assert result['max_acceleration_inconsistency_after_m_s2']<1e-6