import os,json,subprocess,xmlrpc.client,time
from pathlib import Path
import rospy
from nav_msgs.msg import Odometry
rospy.init_node('verify_single_scene',anonymous=True)
rospy.wait_for_message('/payload/odom',Odometry,timeout=30)
master=xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
before=master.lookupNode('/verification','/sim')[2]
r=subprocess.run(['bash','/mnt/c/Users/lenovo/Desktop/空中合力/第一阶段的代码/start-rotortm.sh'],capture_output=True,text=True,timeout=8)
after=master.lookupNode('/verification','/sim')[2]
result={'duplicate_start_returncode':r.returncode,'same_simulator_uri':before==after,'message':r.stdout.strip()}
path=Path(__file__).resolve().parents[4]/'数据/历史实验记录/圆周稳定性修复/重复启动检查.json';path.write_text(json.dumps(result,indent=2))
print(result,flush=True)
if r.returncode!=0 or before!=after:raise RuntimeError('Duplicate launch protection failed')