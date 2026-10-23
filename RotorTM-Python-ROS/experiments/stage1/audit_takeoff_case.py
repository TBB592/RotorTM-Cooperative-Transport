import sys,time,json,csv,hashlib,importlib.util,importlib.machinery,os
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from data_paths import new_run_directory
from pathlib import Path
from dataclasses import replace,asdict
import numpy as np
root=Path(__file__).resolve().parents[2];sys.path[:0]=[str(root/'rotor_tm_sim/src/rotor_tm_sim'),str(root/'experiments/stage1')]
from model_factory import model
from ground_takeoff import initialize_ground,TakeoffController
case=sys.argv[1];out=(Path(os.environ['ROTORTM_AUDIT_OUTPUT_DIR'])/case if os.environ.get('ROTORTM_AUDIT_OUTPUT_DIR') else new_run_directory(Path(os.environ.get('ROTORTM_DATA_ROOT',root.parent/'data'))/'起飞单项核查',case));out.mkdir(parents=True,exist_ok=True)
m=model();initialize_ground(m)
if case=='slow_nominal':
 path=root/'rotor_tm_sim/src/rotor_tm_sim/ground_takeoff.py.before-takeoff-audit'
 loader=importlib.machinery.SourceFileLoader('old_takeoff_audit',str(path));spec=importlib.util.spec_from_loader(loader.name,loader);module=importlib.util.module_from_spec(spec);loader.exec_module(module)
 c=module.TakeoffController(m);c.max_thrust=m.max_thrust.copy();planned=28.;controller_source=path
else:c=TakeoffController(m);planned=c.total_duration;controller_source=root/'rotor_tm_sim/src/rotor_tm_sim/ground_takeoff.py'
if case=='fast_nominal_h05':m.parameters=replace(m.parameters,max_substep=.0005)
if case=='mass_mismatch':
 m.body_masses[0]+=.278*.2;m.inertias[0]*=1.2;m.inv_inertias=np.linalg.inv(m.inertias);m.total_mass=float(m.body_masses.sum())
if case=='limited_thrust':c.max_thrust[:]=1.
end=5. if case in ['zero_thrust','limited_thrust'] else (40. if case=='external_pulse' else planned+6.)
rows=[];ready_since=None;qualified=None;lift_off=None;clipped=0;max_ref_v=0.;max_ref_a=0.;initial=m.state.copy();start=time.perf_counter()
for k in range(int(np.ceil(end/.01))):
 t=k*.01;before=m.state.copy();f,M=c.commands(t)
 if not np.array_equal(before,m.state):raise RuntimeError('Controller modified plant state directly')
 if case=='zero_thrust':f[:]=0.;M[:]=0.
 b=m.geometry()[0];info=m.diagnostics();p,v,a=c.reference(t);q=b[0,6:10]
 ext=np.zeros(3)
 if case=='external_pulse' and c.boundaries[1]+1<=t<c.boundaries[1]+1.4:ext[0]=.2
 clipped+=int(np.any(f>=c.max_thrust-1e-8));max_ref_v=max(max_ref_v,float(np.linalg.norm(v,axis=1).max()));max_ref_a=max(max_ref_a,float(np.linalg.norm(a,axis=1).max()))
 rows.append([t,time.perf_counter()-start,*b.ravel(),*p.ravel(),*v.ravel(),*a.ravel(),*f,*M.ravel(),*info['top_tension'],*ext,float(np.degrees(np.arccos(np.clip(1-2*(q[1]*q[1]+q[2]*q[2]),-1,1))))])
 m.step(.01,f,M,ext)
 after=m.geometry()[0]
 if lift_off is None and after[0,2]>.05:lift_off=t+.01
 actual_ready=bool(c.ready(t+.01))
 if actual_ready:
  if ready_since is None:ready_since=t+.01
  if qualified is None and t+.01-ready_since>=.6:qualified=t+.01
 else:ready_since=None
 if qualified is not None and t+.01-qualified>=2:break
 if k%1000==0:print(case,'t',round(t,2),'z',round(float(after[0,2]),4),flush=True)
headers=['sim_t','wall_elapsed']
for i in range(4):headers += [('payload_' if i==0 else 'uav%d_'%i)+name for name in ['x','y','z','vx','vy','vz','qw','qx','qy','qz','wx','wy','wz']]
for kind in ['ref_p','ref_v','ref_a']:
 for i in range(1,4):headers += [kind+'%d_'%i+k for k in ['x','y','z']]
headers += ['F%d'%i for i in [1,2,3]]+['M%d_'%i+k for i in [1,2,3] for k in ['x','y','z']]+['T%d'%i for i in [1,2,3]]+['external_'+k for k in ['x','y','z']]+['payload_tilt_deg']
with (out/'trajectory.csv').open('w',newline='') as file:w=csv.writer(file);w.writerow(headers);w.writerows(rows)
a=np.asarray(rows);final=m.geometry()[0][0];result={'case':case,'planned_reference_duration_s':planned,'qualified_takeoff_at_sim_s':qualified,'load_liftoff_at_sim_s':lift_off,'simulated_duration_s':float(rows[-1][0]+.01),'compute_wall_s':time.perf_counter()-start,'final_payload_position_m':final[:3].tolist(),'final_speed_m_s':float(np.linalg.norm(final[3:6])),'max_payload_horizontal_displacement_m':float(np.linalg.norm(a[:,[2,3]],axis=1).max()),'max_payload_tilt_deg':float(a[:,-1].max()),'max_thrust_N':a[:,[headers.index('F%d'%i) for i in [1,2,3]]].max(0).tolist(),'max_tension_N':a[:,[headers.index('T%d'%i) for i in [1,2,3]]].max(0).tolist(),'max_reference_speed_m_s':max_ref_v,'max_reference_acceleration_m_s2':max_ref_a,'thrust_limit_contact_steps':clipped,'controller_nominal_masses_kg':getattr(c,'nominal_masses',initial[:0]).tolist(),'plant_body_masses_kg':m.body_masses.tolist(),'all_states_finite':bool(np.isfinite(a).all()),'measurement_assumption':'ideal simulated position, velocity and cable tension; not hardware measurements','no_controller_state_write_verified_every_step':True,'physical_model':'one unilateral elastic-damped link per cable; endpoint-equivalent mass; flat landing gear support; no slack-rope shape dynamics','parameters':asdict(c.parameters) if hasattr(c,'parameters') else {'ascent_s':20,'formation_s':8,'minimum_ready_time_s':30},'source_sha256':{}}
for path in [root/'rotor_tm_sim/src/rotor_tm_sim/flexible_cables.py',controller_source]:
 result['source_sha256'][path.name]=hashlib.sha256(path.read_bytes()).hexdigest()
(out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2),flush=True)
# Record unexpected behavior as failure without changing the measurements.
if case in ['zero_thrust','limited_thrust']:
 if qualified is not None or lift_off is not None:raise RuntimeError('Insufficient thrust unexpectedly lifted the load')
elif case not in ['external_pulse'] and qualified is None:raise RuntimeError('Takeoff did not meet the actual-state criteria')
labels={'slow_nominal':'旧起飞标称工况','fast_nominal':'改进起飞标称工况','fast_nominal_h05':'减半积分子步','zero_thrust':'零推力反例','limited_thrust':'每机1牛限推力反例','mass_mismatch':'载荷质量增加20%失配','external_pulse':'水平外力脉冲扰动'}
(out/'中文数据标记.json').write_text(json.dumps({'实验名称':labels.get(case,case),'实验编号':out.parent.name if os.environ.get('ROTORTM_AUDIT_OUTPUT_DIR') else out.name,'数据性质':'数值仿真','原始数据':'trajectory.csv','统计结果':'summary.json','工况代号':case},ensure_ascii=False,indent=2),encoding='utf-8')
