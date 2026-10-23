import os
import time,json,sys
from pathlib import Path
import rospy
from nav_msgs.msg import Odometry
rospy.init_node('takeoff_realtime_audit',anonymous=True)
rows=[]
def cb(m):rows.append([time.monotonic(),m.header.stamp.to_sec()])
sub=rospy.Subscriber('/payload/odom',Odometry,cb,queue_size=200)
start=time.monotonic()
while time.monotonic()-start<6:time.sleep(.05)
result={'messages':len(rows),'wall_observation_s':time.monotonic()-start}
if len(rows)>1:result.update(wall_interval_s=rows[-1][0]-rows[0][0],simulation_interval_s=rows[-1][1]-rows[0][1],real_time_factor=(rows[-1][1]-rows[0][1])/(rows[-1][0]-rows[0][0]))
out=Path(os.environ.get('ROTORTM_DATA_ROOT',Path(__file__).resolve().parents[3]/'data'))/'第一阶段真实性核查';out.mkdir(exist_ok=True);(out/(sys.argv[1] if len(sys.argv)>1 else '运行速度.json')).write_text(json.dumps(result,indent=2));print(result)