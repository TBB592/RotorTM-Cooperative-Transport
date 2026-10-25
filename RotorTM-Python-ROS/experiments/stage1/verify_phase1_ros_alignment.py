"""Run ROS line mission and replay exact controller snapshots through offline adapter."""
from pathlib import Path
import sys,time,json,csv,copy
import numpy as np,rospy
from std_msgs.msg import String,Float64MultiArray
from nav_msgs.msg import Odometry
from rotor_tm_msgs.msg import PositionCommand
from std_srvs.srv import Trigger
from proposal_phase1_core import configurations,controller,line_reference
out=Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
if (out/'精确输入离线回放核对.json').exists():raise FileExistsError('New output directory required')
rospy.init_node('phase1_alignment',anonymous=True)
state={'phase':'unknown','odom':None,'rotor':[float('nan')]*12};samples=[];rows=[];counts=[0]*3
_,p,u,meta=configurations();controllers=[controller() for _ in range(3)]
def replay(m,i):
 counts[i]+=1
 if state['phase']!='airborne' or counts[i]%10:return
 d=json.loads(m.data);ql={k:np.array(v) if isinstance(v,list) else v for k,v in d['payload'].items()};qd={k:np.array(v) if isinstance(v,list) else v for k,v in d['uav'].items()}
 c=controllers[i];c.height_acceleration_bias=d['height_bias']
 if d['tension_enabled']:raise RuntimeError('Alignment protocol requires tension feedback disabled')
 z=c.cooperative_suspended_payload_controller(ql,{i:qd},p,u,i);F=float(np.asarray(z[2][i]).item());M=z[3][i].ravel()
 samples.append({'index':i,'stamp':ql['sample_time'],'force_abs_error_N':abs(F-d['F']),'moment_max_error_Nm':float(np.max(np.abs(M-d['M']))),'input':d})
def odom(m):
 state['odom']=m;pos=m.pose.pose.position;v=m.twist.twist.linear;q=m.pose.pose.orientation;w=m.twist.twist.angular
 rows.append([m.header.stamp.to_sec(),state['phase'],pos.x,pos.y,pos.z,v.x,v.y,v.z,q.w,q.x,q.y,q.z,w.x,w.y,w.z,*state['rotor']])
subs=[rospy.Subscriber('/simulation/phase',String,lambda m:state.update(phase=m.data)),rospy.Subscriber('/payload/odom_ground_truth',Odometry,odom,queue_size=200),rospy.Subscriber('/system/rotor_forces',Float64MultiArray,lambda m:state.update(rotor=list(m.data)))]
for i in range(3):subs.append(rospy.Subscriber('/controller_%d/replay_snapshot'%(i+1),String,lambda m,i=i:replay(m,i),queue_size=200))
pub=rospy.Publisher('/payload/des_traj',PositionCommand,queue_size=1)
rospy.wait_for_service('/simulation/takeoff',timeout=60);r=rospy.ServiceProxy('/simulation/takeoff',Trigger)();deadline=time.monotonic()+300
while state['phase']!='airborne':
 if time.monotonic()>deadline or state['phase']=='takeoff_timeout_hold':raise RuntimeError('Takeoff failed')
 time.sleep(.03)
t0=state['odom'].header.stamp.to_sec();rate=rospy.Rate(100);deadline=time.monotonic()+400
while not rospy.is_shutdown():
 stamp=state['odom'].header.stamp.to_sec();t=stamp-t0
 if t>=18:break
 if time.monotonic()>deadline:raise RuntimeError('Transport timeout')
 pos,vel,acc=line_reference(t);m=PositionCommand();m.header.stamp=rospy.Time.from_sec(stamp);m.quaternion.w=1
 for field,val in [('position',pos),('velocity',vel),('acceleration',acc)]:getattr(m,field).x,getattr(m,field).y,getattr(m,field).z=map(float,val)
 pub.publish(m);rate.sleep()
for sub in subs:sub.unregister()
with (out/'ROS实际轨迹与旋翼.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.writer(f);w.writerow(['消息时间_秒','阶段','载荷X_米','载荷Y_米','载荷Z_米','VX_米每秒','VY_米每秒','VZ_米每秒','四元数W','四元数X','四元数Y','四元数Z','角速度X','角速度Y','角速度Z']+['旋翼%d_牛'%i for i in range(12)]);w.writerows(rows)
result={'samples':len(samples),'all_three_nodes':sorted(set(s['index'] for s in samples))==[0,1,2],'maximum_force_difference_N':max(s['force_abs_error_N'] for s in samples),'maximum_moment_difference_Nm':max(s['moment_max_error_Nm'] for s in samples),'airborne_stamp':t0,'independent_configuration':meta,'ROS_nominal_snapshots':{str(i):rospy.get_param('/controller_%d/nominal_parameters'%(i+1)) for i in range(3)}}
result['pass']=result['all_three_nodes'] and result['samples']>100 and result['maximum_force_difference_N']<1e-10 and result['maximum_moment_difference_Nm']<1e-10
(out/'精确输入离线回放核对.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8');(out/'输入快照与逐次差异.json').write_text(json.dumps(samples,ensure_ascii=False),encoding='utf-8')
print('replay result',result['pass'],result['samples'],result['maximum_force_difference_N'],flush=True)
if not result['pass']:sys.exit(2)
