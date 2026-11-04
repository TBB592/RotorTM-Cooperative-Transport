#!/usr/bin/env python3
import time,rospy
from std_srvs.srv import Trigger
from std_msgs.msg import String
rospy.init_node('start_ground_takeoff',anonymous=True)
rospy.wait_for_service('/simulation/takeoff',timeout=20)
response=rospy.ServiceProxy('/simulation/takeoff',Trigger)()
print(response.message,flush=True)
if not response.success:raise SystemExit(1)
end=time.monotonic()+240;last=None
while time.monotonic()<end:
 phase=rospy.wait_for_message('/simulation/phase',String,timeout=10).data
 if phase!=last:print('Phase: '+phase,flush=True);last=phase
 if phase=='airborne':print('Takeoff complete. Target hover height: %.3f m.'%float(rospy.get_param('/experiment/mission/height_m',1.)),flush=True);break
else:raise RuntimeError('Takeoff timeout')
