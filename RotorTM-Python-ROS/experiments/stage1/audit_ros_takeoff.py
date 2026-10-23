import os
#!/usr/bin/env python3
import time,csv,json
from pathlib import Path
import numpy as np,rospy
from std_msgs.msg import String,Float64MultiArray
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger
rospy.init_node('verify_ground_takeoff',anonymous=True)
state={'phase':'unknown','support':[0]*4,'thrust':[0]*3,'T':[0]*6,'t0':None};rows=[]
def odom(m):
 t=m.header.stamp.to_sec()
 if state['t0'] is None:state['t0']=t
 p=m.pose.pose.position;v=m.twist.twist.linear;q=m.pose.pose.orientation
 rows.append([t-state['t0'],state['phase'],p.x,p.y,p.z,v.x,v.y,v.z,np.degrees(np.arccos(np.clip(1-2*(q.x*q.x+q.y*q.y),-1,1))),*state['thrust'],*state['T'],*state['support']])
subs=[rospy.Subscriber('/simulation/phase',String,lambda m:state.update(phase=m.data)),rospy.Subscriber('/system/support_forces',Float64MultiArray,lambda m:state.update(support=list(m.data))),rospy.Subscriber('/system/applied_thrust',Float64MultiArray,lambda m:state.update(thrust=list(m.data))),rospy.Subscriber('/rope/endpoint_tensions',Float64MultiArray,lambda m:state.update(T=list(m.data))),rospy.Subscriber('/payload/odom',Odometry,odom,queue_size=100)]
rospy.wait_for_service('/simulation/takeoff',timeout=30)
end=time.monotonic()+300
while not rows or state['phase']=='unknown':
 if time.monotonic()>end:raise RuntimeError('No ground state')
 rospy.sleep(.1)
rospy.sleep(2)
if state['phase']!='ground':raise RuntimeError('Not a fresh ground-start scene')
trigger_wall=time.monotonic(); trigger_sim=rows[-1][0]
response=rospy.ServiceProxy('/simulation/takeoff',Trigger)();print(response.message,flush=True)
if not response.success:raise RuntimeError(response.message)
last=None;airborne=None;airborne_wall=None
while time.monotonic()<end:
 phase=state['phase']
 if phase!=last:print('Phase',phase,flush=True);last=phase
 if phase=='airborne':
  if airborne is None:airborne=rows[-1][0];airborne_wall=time.monotonic()
  if rows[-1][0]-airborne>=5:break
 rospy.sleep(.1)
else:raise RuntimeError('Ground takeoff did not complete')
out=Path(os.environ.get('ROTORTM_DATA_ROOT',Path(__file__).resolve().parents[3]/'data'))/'第一阶段真实性核查/ROS起飞';out.mkdir(parents=True,exist_ok=True)
with (out/'trajectory.csv').open('w',newline='') as f:
 w=csv.writer(f);w.writerow(['t','phase','x','y','z','vx','vy','vz','tilt_deg','F1','F2','F3','T_bottom1','T_bottom2','T_bottom3','T_top1','T_top2','T_top3','support_payload','support_uav1','support_uav2','support_uav3']);w.writerows(rows)
a=np.array([[float(v) for k,v in enumerate(row) if k!=1] for row in rows]);final=np.array(rows[-1][2:5],dtype=float)
result={'success':bool(np.linalg.norm(final-[0,0,1])<.05 and np.max(a[:,8:11])<=4.24),'final_position_m':final.tolist(),'max_thrust_N':a[:,8:11].max(axis=0).tolist(),'max_tilt_deg':float(a[:,7].max()),'initial_support_N':rows[0][18:22],'airborne_at_s':airborne,'takeoff_simulation_s':airborne-trigger_sim,'takeoff_wall_s':airborne_wall-trigger_wall,'phases':list(dict.fromkeys(row[1] for row in rows)),'ground_model':'center-height flat landing-gear unilateral constraints; no friction, restitution or contact polygon','rope_contact_display':'dashed connector for unresolved slack shape; no distributed rope-ground contact dynamics'}
(out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2),flush=True)
if not result['success']:raise RuntimeError('Ground takeoff acceptance failed')
