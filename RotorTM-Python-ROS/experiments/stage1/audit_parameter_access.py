import os
import time,json
from pathlib import Path
import rospy
rospy.init_node('parameter_access_audit',anonymous=True)
def benchmark(fn,n):
 start=time.perf_counter()
 for _ in range(n):fn('/tension_feedback/enabled',True)
 return (time.perf_counter()-start)/n
remote=benchmark(rospy.get_param,100);rospy.get_param_cached('/tension_feedback/enabled',True);cached=benchmark(rospy.get_param_cached,1000)
key='/takeoff_audit/cache_update_probe';rospy.set_param(key,False);assert rospy.get_param_cached(key) is False
rospy.set_param(key,True);end=time.monotonic()+2
while rospy.get_param_cached(key) is not True and time.monotonic()<end:time.sleep(.01)
updated=rospy.get_param_cached(key) is True;rospy.delete_param(key)
result={'remote_read_mean_s':remote,'cached_read_mean_s':cached,'cached_parameter_updates_verified':updated,'calls_per_control_cycle_before':1,'controller_nodes':3}
out=Path(os.environ.get('ROTORTM_DATA_ROOT',Path(__file__).resolve().parents[3]/'data'))/'第一阶段真实性核查';out.mkdir(exist_ok=True);(out/'ROS参数读取基准.json').write_text(json.dumps(result,indent=2));print(result)
assert updated