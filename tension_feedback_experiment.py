#!/usr/bin/env python3
import csv,json,time,sys,subprocess,shutil,os
from pathlib import Path
import numpy as np
import rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
from rotor_tm_msgs.msg import PositionCommand
rospy.init_node('tension_feedback_verification',anonymous=True)
label=sys.argv[1];root=Path(__file__).resolve().parent;out=Path(os.environ.get('ROTORTM_DATA_ROOT',root/'data'))/'历史实验记录/拉力反馈验证'/label;out.mkdir(parents=True,exist_ok=True)
state={'diag':{},'desired':None,'t0':None};rows=[]
def diag(m,i):state['diag'][i]=list(m.data)
def desired(m):state['desired']=m
phase=['hover']
def odom(m):
 t=m.header.stamp.to_sec()
 if state['t0'] is None:state['t0']=t
 if len(state['diag'])!=3 or state['desired'] is None:return
 p=m.pose.pose.position;d=state['desired'].position;q=m.pose.pose.orientation
 row=[t-state['t0'],phase[0],p.x,p.y,p.z,d.x,d.y,d.z,np.degrees(np.arccos(np.clip(1-2*(q.x*q.x+q.y*q.y),-1,1)))]
 for i in range(1,4):row+=state['diag'][i]
 rows.append(row)
subs=[rospy.Subscriber('/payload/odom',Odometry,odom,queue_size=100),rospy.Subscriber('/payload/des_traj',PositionCommand,desired,queue_size=1)]
for i in range(1,4):subs.append(rospy.Subscriber('/controller_%d/tension_feedback'%i,Float64MultiArray,lambda m,k=i:diag(m,k),queue_size=1))
from rotor_tm_traj.srv import StepPose
rospy.wait_for_service('/traj_generator/Step_Pose',timeout=30)
rospy.wait_for_message('/payload/odom',Odometry,timeout=15)
rospy.ServiceProxy('/traj_generator/Step_Pose',StepPose)([0,0,1],0,0,0)
deadline=time.monotonic()+45
while not rows:
 if time.monotonic()>deadline:raise RuntimeError('No feedback diagnostics received')
 rospy.sleep(.1)
start=rows[-1][0]
while rows[-1][0]-start<11:
 if time.monotonic()>deadline:raise RuntimeError('Hover timed out')
 rospy.sleep(.1)
print('Hover completed: '+label,flush=True)
phase[0]='circle'
subprocess.run([sys.executable,str(root/'three_uav_experiment.py')],check=True,timeout=180,env=dict(os.environ,ROTORTM_OUTPUT_DIR=str(out)))
header=['t','phase','x','y','z','x_des','y_des','z_des','tilt_deg']
for i in range(1,4):header+=['target_%d_N'%i,'filtered_%d_N'%i,'correction_%d_N'%i,'active_%d'%i]
with (out/'sensor_feedback.csv').open('w',newline='') as f:
 w=csv.writer(f);w.writerow(header);w.writerows(rows)
summary={}
for name in ['hover','circle']:
 a=np.array([[float(v) for k,v in enumerate(row) if k!=1] for row in rows if row[1]==name])
 err=np.linalg.norm(a[:,1:4]-a[:,4:7],axis=1)
 target=a[:,[8,12,16]];measurement=a[:,[9,13,17]];correction=a[:,[10,14,18]];active=a[:,[11,15,19]]
 summary[name]={'samples':len(a),'position_rmse_m':float(np.sqrt(np.mean(err**2))),'max_tilt_deg':float(a[:,7].max()),'tension_error_rmse_N':float(np.sqrt(np.mean((target-measurement)**2))),'max_abs_correction_N':float(np.abs(correction).max()),'active_fraction':float(active.mean())}
summary['measurement']='Ideal simulated sensor force, filtered; not hardware data. Unsynchronized ROS callbacks may introduce small comparison errors.'
(out/'feedback_summary.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary,indent=2),flush=True)
