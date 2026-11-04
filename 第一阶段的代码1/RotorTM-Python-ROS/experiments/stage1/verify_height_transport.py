from pathlib import Path
import sys,json,csv,time
import numpy as np,rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import String,Float64MultiArray
from rotor_tm_msgs.msg import PositionCommand
from std_srvs.srv import Trigger
root=Path(__file__).resolve().parents[2];sys.path.insert(0,str(root/'rotor_tm_traj/traj'))
from traj import traj
out=Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
rospy.init_node('height_bias_transport_trial',anonymous=True)
state={'phase':'unknown','odom':None,'T':[0.]*6,'F':[0.]*3,'bias':[[0.]*4 for i in range(3)],'desired':[0.,0.,1.]};rows=[]
def odom(m):
 state['odom']=m
 p=m.pose.pose.position;v=m.twist.twist.linear;q=m.pose.pose.orientation
 tilt=float(np.degrees(np.arccos(np.clip(1-2*(q.x*q.x+q.y*q.y),-1,1))))
 rows.append([m.header.stamp.to_sec(),state['phase'],p.x,p.y,p.z,v.x,v.y,v.z,*state['desired'],tilt,*state['F'],*state['T'],*[x[1] for x in state['bias']]])
subs=[rospy.Subscriber('/payload/odom',Odometry,odom,queue_size=200),rospy.Subscriber('/simulation/phase',String,lambda m:state.update(phase=m.data)),rospy.Subscriber('/system/applied_thrust',Float64MultiArray,lambda m:state.update(F=list(m.data))),rospy.Subscriber('/rope/endpoint_tensions',Float64MultiArray,lambda m:state.update(T=list(m.data)))]
for i in range(3):subs.append(rospy.Subscriber('/controller_%d/height_bias'%(i+1),Float64MultiArray,lambda m,i=i:state['bias'].__setitem__(i,list(m.data))))
pub=rospy.Publisher('/payload/des_traj',PositionCommand,queue_size=1)
rospy.wait_for_service('/simulation/takeoff',timeout=40);deadline=time.monotonic()+60
keys=['/sim/physical_parameters','/sim/takeoff_nominal_parameters']+['/controller_%d/nominal_parameters'%i for i in range(1,4)]
while state['odom'] is None or not all(rospy.has_param(k) for k in keys):
 if time.monotonic()>deadline:raise RuntimeError('Initial states or parameters missing')
 time.sleep(.05)
meta={'control':rospy.get_param('/control'),'feedback':rospy.get_param('/tension_feedback'),'snapshots':{k:rospy.get_param(k) for k in keys},'trajectory':'world-frame reference [0,0,1] -> 2 complete turns -> [0,0,1]; never initialized from shifted actual altitude','hover_before_circle_s':30.,'circle_s':28.,'final_hold_s':10.}
(out/'配置与参数快照.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8')
r=rospy.ServiceProxy('/simulation/takeoff',Trigger)()
if not r.success:raise RuntimeError(r.message)
deadline=time.monotonic()+250
while state['phase']!='airborne':
 if state['phase']=='takeoff_timeout_hold' or time.monotonic()>deadline:raise RuntimeError('Takeoff failed; do not label a flight success')
 time.sleep(.05)
t0=state['odom'].header.stamp.to_sec();q=traj();q.circle(0,np.array([0.,0.,1.]),1.,10.,12.)
rate=rospy.Rate(100);last=None;deadline=time.monotonic()+300
while not rospy.is_shutdown():
 stamp=state['odom'].header.stamp.to_sec();t=stamp-t0
 if t>=68:break
 if time.monotonic()>deadline:raise RuntimeError('Flight did not finish within wall-clock limit')
 if t<=30:p=np.array([0.,0.,1.]);v=np.zeros(3);a=np.zeros(3);j=np.zeros(3)
 else:
  q.circle(t-30);p=np.array(q.state_struct['pos_des']).reshape(3);v=np.array(q.state_struct['vel_des']).reshape(3);a=np.array(q.state_struct['acc_des']).reshape(3);j=np.array(q.state_struct['jrk_des']).reshape(3)
 msg=PositionCommand();msg.header.stamp=rospy.Time.from_sec(stamp);msg.header.frame_id='simulator';msg.quaternion.w=1.
 for field,val in [('position',p),('velocity',v),('acceleration',a),('jerk',j)]:
  target=getattr(msg,field);target.x,target.y,target.z=map(float,val)
 state['desired']=p.tolist();pub.publish(msg)
 if int(t//10)!=last:print('elapsed_sim',round(t,2),'height',state['odom'].pose.pose.position.z,flush=True);last=int(t//10)
 rate.sleep()
with (out/'中文原始采样.csv').open('w',encoding='utf-8-sig',newline='') as f:
 w=csv.writer(f);w.writerow(['消息时间_秒','阶段','实际X_米','实际Y_米','实际Z_米','实际VX_米每秒','实际VY_米每秒','实际VZ_米每秒','参考X_米','参考Y_米','参考Z_米','载荷倾角_度','推力1_牛','推力2_牛','推力3_牛']+['绳端拉力%d_牛'%i for i in range(1,7)]+['高度补偿%d_米每平方秒'%i for i in range(1,4)]);w.writerows(rows)
a=np.array([[float(x) for k,x in enumerate(row) if k!=1] for row in rows]);t=a[:,0]-t0;hover=(t>=25)&(t<30);circle=(t>=30)&(t<58);final=t>=63;err=np.linalg.norm(a[:,1:4]-a[:,7:10],axis=1)
summary={'高度补偿开启':bool(meta['control']['height_bias']['enabled']),'拉力反馈开启':bool(meta['feedback']['enabled']),'真实载荷含端点质量_千克':meta['snapshots'][keys[0]]['body_masses_kg'][0],'标称载荷含端点质量_千克':meta['snapshots'][keys[1]]['body_masses_kg'][0],'初始悬停末5秒高度平均误差_米':float(np.mean(a[hover,3]-1)),'圆周位置RMSE_米':float(np.sqrt(np.mean(err[circle]**2))),'圆周最大位置误差_米':float(err[circle].max()),'终点保持末5秒高度平均误差_米':float(np.mean(a[final,3]-1)),'终点位置误差_米':float(np.linalg.norm(a[-1,1:4]-[0,0,1])),'最大单机推力_牛':float(a[:,11:14].max()),'最大载荷倾角_度':float(a[:,10].max()),'最小绳端拉力_牛':float(a[:,14:20].min()),'最大补偿加速度绝对值_米每平方秒':float(np.abs(a[:,20:23]).max()),'每秒消息样本可能异步':True,'空中起始消息时间戳':t0,'数据性质':'数值仿真，控制器未接收真实质量'}
(out/'结果摘要.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(summary,ensure_ascii=False),flush=True)