import os
from pathlib import Path
import sys,json,csv
import numpy as np
root=Path(__file__).resolve().parents[2];sys.path[:0]=[str(root/'rotor_tm_sim/src/rotor_tm_sim'),str(root/'experiments/stage1')]
from model_factory import model
from flexible_cables import rotations
batches=sorted((Path(os.environ.get('ROTORTM_DATA_ROOT',root.parent/'data'))/'起飞核查').glob('第*'))
out=batches[-1] if batches else Path(os.environ.get('ROTORTM_DATA_ROOT',root.parent/'data'))/'第一阶段真实性核查';checks={}
# Independent no-input freefall check, with the support plane disabled.
m=model();initial=m.geometry()[0];masses=m.body_masses.copy();com0=(initial[:,:3]*masses[:,None]).sum(0)/masses.sum();trace=[]
for k in range(21):
 t=k*.01;b=m.geometry()[0];com=(b[:,:3]*masses[:,None]).sum(0)/masses.sum();trace.append([t,*com])
 if k<20:m.step(.01,np.zeros(3),np.zeros((3,3)))
expected=com0+np.array([0,0,-.5*9.81*.2**2]);residual=float(np.linalg.norm(np.array(trace[-1][1:])-expected))
np.savetxt(out/'零输入自由落体.csv',np.array(trace),delimiter=',',header='t,com_x,com_y,com_z',comments='')
checks['zero_input_freefall']={'duration_s':.2,'expected_COM_drop_m':.5*9.81*.2**2,'actual_COM_drop_m':float(com0[2]-trace[-1][3]),'position_residual_m':residual,'within_1e_7_m':residual<1e-7}
# Independent momentum balance from stored state differences and external forces.
for case in ['fast_nominal','mass_mismatch','external_pulse']:
 a=np.genfromtxt(out/case/'trajectory.csv',delimiter=',',names=True);s=json.loads((out/case/'summary.json').read_text(encoding='utf-8'));masses=np.array(s['plant_body_masses_kg']);momentum=np.zeros((len(a),3));external=np.zeros_like(momentum)
 for i in range(4):
  prefix='payload_' if i==0 else f'uav{i}_'
  momentum+=masses[i]*np.column_stack([a[prefix+k] for k in ['vx','vy','vz']])
  if i:
   R=rotations(np.column_stack([a[prefix+k] for k in ['qw','qx','qy','qz']]))
   external+=a[f'F{i}'][:,None]*R[:,:,2]
 external+=np.column_stack([a['external_'+k] for k in ['x','y','z']]);external[:,2]-=masses.sum()*9.81
 derivative=np.gradient(momentum,a['sim_t'],axis=0,edge_order=2);r=np.linalg.norm(derivative-external,axis=1)
 selection=(a['payload_z']>.07)&(a['sim_t']>.2)&(a['sim_t']<a['sim_t'][-1]-.1)
 # Exclude force discontinuities and neighboring finite-difference windows.
 pulse=np.linalg.norm(np.diff(np.column_stack([a['external_'+k] for k in ['x','y','z']]),axis=0),axis=1)
 for index in np.flatnonzero(pulse>1e-8):selection &= abs(a['sim_t']-a['sim_t'][index])>.1
 values=r[selection]
 checks[case]={'samples_in_flight':int(selection.sum()),'mean_total_momentum_force_residual_N':float(values.mean()),'max_total_momentum_force_residual_N':float(values.max()),'within_0_02_N':bool(values.max()<.02),'method':'central difference of total stored momentum versus sum of actual thrust vectors, gravity and injected disturbance; no rope-force reuse'}
 if case=='mass_mismatch':checks[case]['controller_and_plant_mass_differ']=s['controller_nominal_masses_kg']!=s['plant_body_masses_kg']
# Substep comparison uses the same stored simulation times and actual positions.
a=np.genfromtxt(out/'fast_nominal/trajectory.csv',delimiter=',',names=True);b=np.genfromtxt(out/'fast_nominal_h05/trajectory.csv',delimiter=',',names=True);common=a['sim_t']<=b['sim_t'][-1];difference=np.column_stack([a['payload_'+k][common]-np.interp(a['sim_t'][common],b['sim_t'],b['payload_'+k]) for k in ['x','y','z']]);maxdiff=float(np.linalg.norm(difference,axis=1).max())
checks['takeoff_substep_convergence']={'substeps_s':[.001,.0005],'maximum_payload_position_difference_m':maxdiff,'within_0_002_m':maxdiff<.002}
(out/'独立动力学核查.json').write_text(json.dumps(checks,indent=2));print(json.dumps(checks,indent=2))
assert checks['zero_input_freefall']['within_1e_7_m']
assert checks['takeoff_substep_convergence']['within_0_002_m']
for name in ['fast_nominal','mass_mismatch','external_pulse']:assert checks[name]['within_0_02_N']