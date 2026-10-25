from pathlib import Path
import json,csv,time,sys
import numpy as np,rospy
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger
rospy.init_node('verify_nominal_parameter_wiring',anonymous=True)
out=Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
end=time.monotonic()+90
keys=['/sim/physical_parameters','/sim/takeoff_nominal_parameters']+['/controller_%d/nominal_parameters'%i for i in range(1,4)]
while not all(rospy.has_param(k) for k in keys):
 if time.monotonic()>end:raise RuntimeError('Parameter snapshots missing')
 time.sleep(.1)
snap={k:rospy.get_param(k) for k in keys}
(out/'ROS参数快照.json').write_text(json.dumps(snap,ensure_ascii=False,indent=2),encoding='utf-8')
physical=snap[keys[0]]['body_masses_kg'][0]
for k in keys[1:]:
 if abs(snap[k]['body_masses_kg'][0]-.287)>1e-10:raise RuntimeError('Nominal mass leaked or changed')
if abs(physical-.3426)>1e-10:raise RuntimeError('Physical heavy configuration did not load')
state={'phase':'unknown','odom':None};rows=[]
def cb(m):
 state['odom']=m;p=m.pose.pose.position;v=m.twist.twist.linear
 rows.append([m.header.stamp.to_sec(),state['phase'],p.x,p.y,p.z,v.x,v.y,v.z])
sub=[rospy.Subscriber('/payload/odom',Odometry,cb,queue_size=100),rospy.Subscriber('/simulation/phase',String,lambda m:state.update(phase=m.data))]
rospy.wait_for_service('/simulation/takeoff',timeout=20)
while state['odom'] is None or state['phase']=='unknown':time.sleep(.05)
response=rospy.ServiceProxy('/simulation/takeoff',Trigger)()
if not response.success:raise RuntimeError(response.message)
end=time.monotonic()+150;handover=None
while time.monotonic()<end:
 if state['phase']=='airborne':
  if handover is None:handover=state['odom'].header.stamp.to_sec()
  if state['odom'].header.stamp.to_sec()-handover>=4:break
 if state['phase']=='takeoff_timeout_hold':break
 time.sleep(.05)
with (out/'中文ROS状态.csv').open('w',encoding='utf-8-sig',newline='') as f:
 w=csv.writer(f);w.writerow(['消息时间戳_秒','阶段','X_米','Y_米','Z_米','VX_米每秒','VY_米每秒','VZ_米每秒']);w.writerows(rows)
last=state['odom'];z=last.pose.pose.position.z
result={'验证目的':'真实与标称参数独立接线，不把高度偏差隐藏为成功','真实载荷含端点质量_千克':physical,'起飞及三机空中控制标称质量_千克':.287,'参数接线检查通过':True,'实际末阶段':state['phase'],'实际末高度_米':z,'目标高度_米':1.,'末高度偏差_米':z-1.,'发生空中交接':handover is not None,'说明':'空中质量失配造成的运动偏差是待研究问题，本轮不调整控制增益以掩盖它'}
(out/'ROS接线结果.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(result,ensure_ascii=False),flush=True)