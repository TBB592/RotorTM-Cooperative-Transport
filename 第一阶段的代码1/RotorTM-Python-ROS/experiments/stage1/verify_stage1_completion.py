"""Full transport experiment. Logs actual dynamics even on failure."""
import sys,json,csv,time,threading
from pathlib import Path
import numpy as np,rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Wrench
from std_msgs.msg import String,Float64MultiArray
from std_srvs.srv import Trigger
from rotor_tm_msgs.msg import PositionCommand
root=Path(__file__).resolve().parents[2];sys.path.insert(0,str(root/'rotor_tm_traj/traj'))
from traj import traj
out=Path(sys.argv[1]);case=json.loads(sys.argv[2]);out.mkdir(parents=True,exist_ok=True)
rospy.init_node('stage1_completion_trial',anonymous=True)
lock=threading.RLock();state={'phase':'unknown','truth':None,'uav':[None]*3,'measured':None,'T':[float('nan')]*6,'F':[float('nan')]*3,'strain':[float('nan')]*3,'slack':[float('nan')]*3,'bias':[float('nan')]*3,'desired':[0.,0.,1.],'ext':[0.,0.,0.],'t0':None};rows=[]
def values(m):
 p=m.pose.pose.position;v=m.twist.twist.linear;q=m.pose.pose.orientation;w=m.twist.twist.angular
 return [p.x,p.y,p.z,v.x,v.y,v.z,q.w,q.x,q.y,q.z,w.x,w.y,w.z]
def truth(m):
 with lock:
  state['truth']=m
  row=[m.header.stamp.to_sec(),state['phase'],*values(m),*state['desired'],*state['F'],*state['T'],*state['strain'],*state['slack'],*state['bias'],*state['ext']]
  for u in state['uav']:row+=values(u) if u else [float('nan')]*13
  row+=values(state['measured']) if state['measured'] else [float('nan')]*13
  row+=[state['measured'].header.stamp.to_sec() if state['measured'] else float('nan')];rows.append(row)
def put(k,v):
 with lock:state[k]=v
subs=[rospy.Subscriber('/payload/odom_ground_truth',Odometry,truth,queue_size=300),rospy.Subscriber('/payload/odom',Odometry,lambda m:put('measured',m),queue_size=1),rospy.Subscriber('/simulation/phase',String,lambda m:put('phase',m.data))]
for topic,key in [('/system/applied_thrust','F'),('/rope/endpoint_tensions','T'),('/rope/max_strain','strain'),('/rope/slack_segments','slack')]:subs.append(rospy.Subscriber(topic,Float64MultiArray,lambda m,k=key:put(k,list(m.data))))
for i in range(3):
 subs.append(rospy.Subscriber('/dragonfly%d/odom_ground_truth'%(i+1),Odometry,lambda m,i=i:state['uav'].__setitem__(i,m)))
 subs.append(rospy.Subscriber('/controller_%d/height_bias'%(i+1),Float64MultiArray,lambda m,i=i:state['bias'].__setitem__(i,m.data[1])))
pub=rospy.Publisher('/payload/des_traj',PositionCommand,queue_size=1);extpub=rospy.Publisher('/payload/ext_wrench',Wrench,queue_size=1)
status='failed';failure=None;meta={'case':case,'trajectory':'fixed world reference [0,0,1], hover30, circle28(two turns), hold10','sensor_scope':'noise/delay in airborne payload/UAV odometry and force only; takeoff uses ideal sensors','external_definition':'world-frame force at payload COM: +X 0.25 N, t42..43 s with sine-squared ramp; no external torque'}
try:
 rospy.wait_for_service('/simulation/takeoff',timeout=60);deadline=time.monotonic()+60
 keys=['/sim/physical_parameters','/sim/takeoff_nominal_parameters']+['/controller_%d/nominal_parameters'%i for i in range(1,4)]
 while state['truth'] is None or not all(rospy.has_param(k) for k in keys):
  if time.monotonic()>deadline:raise RuntimeError('Missing initial states/parameters')
  time.sleep(.05)
 meta.update(control=rospy.get_param('/control'),sensors=rospy.get_param('/sensors'),snapshots={k:rospy.get_param(k) for k in keys})
 response=rospy.ServiceProxy('/simulation/takeoff',Trigger)()
 if not response.success:raise RuntimeError(response.message)
 deadline=time.monotonic()+320
 while state['phase']!='airborne':
  if state['phase']=='takeoff_timeout_hold' or time.monotonic()>deadline:raise RuntimeError('Takeoff readiness failed')
  time.sleep(.03)
 t0=state['truth'].header.stamp.to_sec();state['t0']=t0;meta['airborne_stamp']=t0
 q=traj();q.circle(0,np.array([0.,0.,1.]),1.,10.,12.);rate=rospy.Rate(100);deadline=time.monotonic()+500;last=-1
 while not rospy.is_shutdown():
  m=state['truth'];stamp=m.header.stamp.to_sec();t=stamp-t0
  if t>=68:status='completed';break
  if time.monotonic()>deadline:raise RuntimeError('Wall-clock limit')
  if t<=30:p=np.array([0.,0.,1.]);v=a=j=np.zeros(3)
  else:
   q.circle(t-30);p=np.array(q.state_struct['pos_des']).reshape(3);v=np.array(q.state_struct['vel_des']).reshape(3);a=np.array(q.state_struct['acc_des']).reshape(3);j=np.array(q.state_struct['jrk_des']).reshape(3)
  msg=PositionCommand();msg.header.stamp=rospy.Time.from_sec(stamp);msg.header.frame_id='simulator';msg.quaternion.w=1.
  for field,val in [('position',p),('velocity',v),('acceleration',a),('jerk',j)]:getattr(msg,field).x,getattr(msg,field).y,getattr(msg,field).z=map(float,val)
  put('desired',p.tolist());pub.publish(msg)
  force=.25*np.sin(np.pi*(t-42))**2 if case.get('external') and 42<=t<=43 else 0.
  wrench=Wrench();wrench.force.x=float(force);put('ext',[float(force),0.,0.]);extpub.publish(wrench)
  b=np.asarray(values(m));tilt=np.degrees(np.arccos(np.clip(1-2*(b[7]**2+b[8]**2),-1,1)))
  if not np.isfinite(b).all() or np.linalg.norm(b[:3]-p)>3 or tilt>45:raise RuntimeError('Safety stop: divergent dynamics; retained as failure')
  if int(t//10)!=last:print('sim_s',round(t,2),'z',round(b[2],5),'tilt',round(tilt,3),flush=True);last=int(t//10)
  rate.sleep()
except Exception as e:failure=repr(e);print(failure,flush=True)
finally:
 try:extpub.publish(Wrench())
 except Exception:pass
 with lock:
  meta['recording_end_stamp']=state['truth'].header.stamp.to_sec() if state['truth'] else None
  saved_rows=list(rows)
 for sub in subs:sub.unregister()
 fields=['X_米','Y_米','Z_米','VX_米每秒','VY_米每秒','VZ_米每秒','四元数W','四元数X','四元数Y','四元数Z','角速度X_弧度每秒','角速度Y_弧度每秒','角速度Z_弧度每秒']
 header=['消息时间_秒','阶段']+['载荷真值'+x for x in fields]+['参考'+x+'_米' for x in 'XYZ']+['推力%d_牛'%i for i in range(1,4)]+['绳端拉力%d_牛'%i for i in range(1,7)]+['应变%d'%i for i in range(1,4)]+['松弛段%d'%i for i in range(1,4)]+['高度补偿%d_米每平方秒'%i for i in range(1,4)]+['外力'+x+'_牛' for x in 'XYZ']
 for i in range(1,4):header+=['无人机%d真值'%i+x for x in fields]
 header+=['载荷测量'+x for x in fields]+['载荷测量时间_秒']
 with (out/'中文原始采样.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.writer(f);w.writerow(header);w.writerows(saved_rows)
 meta.update(status=status,failure=failure,samples=len(saved_rows));(out/'配置与运行状态.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8')
 print(status,'samples',len(rows),flush=True)
if status!='completed':sys.exit(2)
