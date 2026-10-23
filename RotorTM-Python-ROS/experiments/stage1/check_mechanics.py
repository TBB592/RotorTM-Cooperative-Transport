import os
import sys,json
from pathlib import Path
import numpy as np
root=Path(__file__).resolve().parents[2];sys.path[:0]=[str(root/'rotor_tm_sim/src/rotor_tm_sim'),str(root/'tests')]
from model_factory import model
from flexible_cables import segment_forces
from ground_takeoff import initialize_ground
m=model();A=np.vstack([np.ones(3),m.rho[:,1],-m.rho[:,0]])
T=np.linalg.solve(A,np.array([m.body_masses[0]*m.gravity,0,0]))
b=m.geometry()[0];b[1:,2]=b[0,2]+m.rho[:,2]+m.lengths*(1+T/m.parameters.axial_rigidity)
thrust=m.body_masses[1:]*m.gravity+T
d=m.derivative(m.state,thrust,np.zeros((3,3))).reshape(4,13)
force_balance=abs(T.sum()-m.body_masses[0]*m.gravity);moment=np.cross(m.rho,np.column_stack([np.zeros((3,2)),T])).sum(0)
# An independent, identical perturbation at three integrator resolutions.
models=[];trajectories=[]
from dataclasses import replace
for h in [.001,.0005,.00025]:
 x=model();x.parameters=replace(x.parameters,max_substep=h);x.state=m.state.copy();x.state[0]+=.005;x.state[2]+=.001;trace=[]
 for _ in range(100):
  x.step(.01,thrust,np.zeros((3,3)));trace.append(x.geometry()[0][:,:6].copy())
 trajectories.append(np.array(trace))
 models.append(x)
pos=[x.geometry()[0][:,:3] for x in models];speed=[x.geometry()[0][:,3:6] for x in models]
conv={'h_s':[.001,.0005,.00025],'position_difference_1ms_vs_025ms_m':float(np.max(np.linalg.norm(trajectories[0][:,:,:3]-trajectories[2][:,:,:3],axis=2))),'position_difference_05ms_vs_025ms_m':float(np.max(np.linalg.norm(trajectories[1][:,:,:3]-trajectories[2][:,:,:3],axis=2))),'velocity_difference_1ms_vs_025ms_m_s':float(np.max(np.linalg.norm(speed[0]-speed[2],axis=1))),'duration_s':1.,'initial_displacement_m':[.005,0,.001], 'comparison':'maximum over all stored 0.01 s samples','scope':'constant equilibrium thrust after small displacement; local numerical convergence, not closed-loop robustness'}
# Force reciprocity and damping dissipation, separate from the controller.
p=np.array([[[0.,0,0],[0,0,1.01]]]);v=np.zeros_like(p);v[0,1,2]=.1
forces,t=segment_forces(p,v,np.array([[1.]]),500,5)
power=float(np.sum(forces*v));elastic_rate=500*.01*.1
result={'static_tensions_N':T.tolist(),'static_thrusts_N':thrust.tolist(),'payload_effective_mass_kg':float(m.body_masses[0]),'total_effective_mass_kg':m.total_mass,'force_balance_residual_N':float(force_balance),'moment_balance_residual_Nm':float(np.linalg.norm(moment)),'max_static_acceleration_m_s2':float(np.max(np.abs(d[:,3:6]))),'max_static_angular_acceleration_rad_s2':float(np.max(np.abs(d[:,10:13]))),'spring_force_reciprocity_residual_N':float(np.linalg.norm(forces.sum(axis=1))),'damper_dissipation_rate_W':power+elastic_rate,'convergence':conv}
result['success']=bool(force_balance<1e-9 and np.linalg.norm(moment)<1e-9 and np.max(np.abs(d[:,3:6]))<1e-8 and conv['position_difference_1ms_vs_025ms_m']<1e-4 and power+elastic_rate<0)
out=Path(os.environ.get('ROTORTM_DATA_ROOT',root.parent/'data'))/'历史实验记录/第一阶段验证/力学与数值检查';out.mkdir(parents=True,exist_ok=True);(out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
if not result['success']:raise RuntimeError('Mechanics checks failed')
