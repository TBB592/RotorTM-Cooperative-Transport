import os
#!/usr/bin/env python3
"""One fresh-start baseline mission. Fails closed on missing or unsafe data."""
import csv,json,time,sys,threading
from pathlib import Path
import numpy as np
import rospy
from nav_msgs.msg import Odometry
from rotor_tm_msgs.msg import PositionCommand,FMCommand
from std_msgs.msg import Float64MultiArray
root=Path(__file__).resolve().parents[2];sys.path.insert(0,str(root/'rotor_tm_sim/src/rotor_tm_sim'))
from stage1_reference import mission_reference,DURATION
label=sys.argv[1];repeat=int(sys.argv[2]);out=Path(os.environ.get('ROTORTM_DATA_ROOT',root.parent/'data'))/'历史实验记录/第一阶段验证'/label/('run%d'%repeat);out.mkdir(parents=True,exist_ok=True)
rospy.init_node('stage1_mission',anonymous=True)
pub=rospy.Publisher('/payload/des_traj',PositionCommand,queue_size=1,tcp_nodelay=True)
state={'initial':None,'t0':None,'robots':{},'commands':{},'tension':None,'thrust':None};rows=[];done=threading.Event();failure=[]
def body(m):
 p=m.pose.pose.position;v=m.twist.twist.linear;q=m.pose.pose.orientation;w=m.twist.twist.angular
 return [p.x,p.y,p.z,v.x,v.y,v.z,q.w,q.x,q.y,q.z,w.x,w.y,w.z]
def robot(m,i):state['robots'][i]=body(m)
def command(m,i):state['commands'][i]=[float(m.thrust),m.moments.x,m.moments.y,m.moments.z]
def odom(m):
 if done.is_set():return
 b=body(m);stamp=m.header.stamp.to_sec()
 if state['t0'] is None:state['t0']=stamp;state['initial']=b[:3]
 t=stamp-state['t0'];phase,p,v,a=mission_reference(t,state['initial'])
 target=PositionCommand();target.header=m.header;target.position.x,target.position.y,target.position.z=map(float,p);target.velocity.x,target.velocity.y,target.velocity.z=map(float,v);target.acceleration.x,target.acceleration.y,target.acceleration.z=map(float,a);target.quaternion.w=1
 pub.publish(target)
 if len(state['robots'])==3 and len(state['commands'])==3:
  row=[t,phase,*b,*p,*v,*a]
  for i in range(1,4):row+=state['robots'][i]
  for i in range(1,4):row+=state['commands'][i]
  row+=list(state['tension']) if state['tension'] is not None else [float('nan')]*6
  rows.append(row)
  numeric=np.asarray([val for k,val in enumerate(row[:75]) if k!=1],dtype=float)
  if not np.isfinite(numeric).all() or np.linalg.norm(b[:3])>10:
   failure.append('Nonfinite or escaped state');done.set()
 if t>=DURATION:done.set()
subs=[]
for i in range(1,4):
 subs.append(rospy.Subscriber('/dragonfly%d/odom'%i,Odometry,lambda m,k=i:robot(m,k),queue_size=1))
 subs.append(rospy.Subscriber('/controller_%d/dragonfly%d/fm_cmd'%(i,i),FMCommand,lambda m,k=i:command(m,k),queue_size=1))
subs.append(rospy.Subscriber('/rope/endpoint_tensions',Float64MultiArray,lambda m:state.update(tension=list(m.data)),queue_size=1))
subs.append(rospy.Subscriber('/payload/odom',Odometry,odom,queue_size=1,tcp_nodelay=True))
end=time.monotonic()+420;last=-1
while not done.is_set() and not rospy.is_shutdown():
 if time.monotonic()>end:failure.append('Mission timeout');break
 if rows:
  k=int(rows[-1][0]//10)
  if k!=last:print(label,repeat,'time',round(rows[-1][0],1),rows[-1][1],flush=True);last=k
 time.sleep(.2)
headers=['t','phase']+['p_'+x for x in ['x','y','z','vx','vy','vz','qw','qx','qy','qz','wx','wy','wz']]+['des_'+x for x in ['x','y','z','vx','vy','vz','ax','ay','az']]
for i in range(1,4):headers+=['uav%d_'%i+x for x in ['x','y','z','vx','vy','vz','qw','qx','qy','qz','wx','wy','wz']]
for i in range(1,4):headers+=['uav%d_'%i+x for x in ['thrust','Mx','My','Mz']]
headers+=['T_bottom%d'%i for i in range(1,4)]+['T_top%d'%i for i in range(1,4)]
with (out/'trajectory.csv').open('w',newline='') as f:w=csv.writer(f);w.writerow(headers);w.writerows(rows)
if failure:raise RuntimeError(str(failure))
a=np.array([[float(v) for k,v in enumerate(row) if k!=1] for row in rows]);phases=np.array([row[1] for row in rows])
# Numeric columns: t=0, payload=1:14, desired=14:23, robots=23:62, commands=62:74, tensions=74:80.
error=np.linalg.norm(a[:,1:4]-a[:,14:17],axis=1);tilt=np.degrees(np.arccos(np.clip(1-2*(a[:,8]**2+a[:,9]**2),-1,1)))
separation=np.minimum.reduce([np.linalg.norm(a[:,23+13*i:26+13*i]-a[:,23+13*j:26+13*j],axis=1) for i,j in [(0,1),(0,2),(1,2)]])
thrust=a[:,[62,66,70]];targethold=(phases=='final_hold')&(a[:,0]>=80)
success=bool(len(a)>1000 and a[-1,0]>=81.9 and np.max(error[targethold])<.05 and np.max(np.linalg.norm(a[targethold,4:7],axis=1))<.05 and np.max(tilt)<5 and np.min(separation)>.25 and np.max(thrust)<4.24)
result={'label':label,'repeat':repeat,'success':success,'samples':len(a),'max_tilt_deg':float(tilt.max()),'min_uav_separation_m':float(separation.min()),'max_commanded_thrust_N':float(thrust.max()),'min_commanded_thrust_margin_N':float(4.239-thrust.max()),'final_error_m':float(error[-1]),'phases':{},'model':rospy.get_param('/sim/rope_model'),'tension_feedback_enabled':rospy.get_param('/tension_feedback/enabled'),'ground_start':False,'reference':'identical 82 s mission; 1 m line in 8 s; radius 1 m full circle in 26 s with quintic angular time law','limitations':'ROS state/command callbacks asynchronous; no wind or sensor errors in these baseline cases.'}
for name in sorted(set(phases)):
 k=phases==name
 result['phases'][name]={'rmse_m':float(np.sqrt(np.mean(error[k]**2))),'max_error_m':float(error[k].max()),'max_tilt_deg':float(tilt[k].max())}
for name,start in [('line_hold',28),('return_hold',42),('final_hold',74)]:
 k=np.flatnonzero(phases==name);settling=None
 for j in k:
  window=(a[:,0]>=a[j,0])&(a[:,0]<=a[j,0]+1)&(phases==name)
  if a[k[-1],0]-a[j,0]>=1 and np.max(error[window])<.05 and np.max(np.linalg.norm(a[window,4:7],axis=1))<.05:
   settling=float(a[j,0]-start);break
 result['phases'][name]['settling_time_s_with_1s_dwell']=settling
(out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2),flush=True)
if not success:raise RuntimeError('Mission did not pass predefined acceptance; keep data for analysis')
