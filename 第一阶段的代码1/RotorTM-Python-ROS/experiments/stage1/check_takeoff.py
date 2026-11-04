import sys,time,csv,json
from pathlib import Path
import numpy as np
root=Path(__file__).resolve().parents[2];sys.path[:0]=[str(root/'rotor_tm_sim/src/rotor_tm_sim'),str(root/'tests')]
from model_factory import model
from ground_takeoff import initialize_ground,TakeoffController
m=model();initialize_ground(m);c=TakeoffController(m);rows=[]
for k in range(3500):
 t=k*.01;f,M=c.commands(t);m.step(.01,f,M)
 b=m.geometry()[0];info=m.diagnostics();q=b[0,6:10]
 rows.append([t,*b[0,:6],*b[1:,2],*info['top_tension'],*f,np.degrees(np.arccos(np.clip(1-2*(q[1]*q[1]+q[2]*q[2]),-1,1)))])
 if k%500==0:print(round(t,2),b[0,:3],b[1:,2],flush=True)
out=root.parent.parent/'数据/历史实验记录/第一阶段验证/起飞检查';out.mkdir(parents=True,exist_ok=True)
with (out/'takeoff.csv').open('w',newline='') as file:
 w=csv.writer(file);w.writerow(['t','x','y','z','vx','vy','vz','uav1_z','uav2_z','uav3_z','T1','T2','T3','F1','F2','F3','tilt_deg']);w.writerows(rows)
result={'ready':c.ready(35),'final_payload_position':b[0,:3].tolist(),'final_velocity':b[0,3:6].tolist(),'max_thrust_N':np.max(np.array(rows)[:,13:16],axis=0).tolist()}
(out/'summary.json').write_text(json.dumps(result,indent=2));print(result,flush=True)
if not result['ready']:raise RuntimeError('Takeoff failed acceptance')
