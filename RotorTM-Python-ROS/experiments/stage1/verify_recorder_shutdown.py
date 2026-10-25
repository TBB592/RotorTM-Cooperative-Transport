"""Real ROS shutdown check for recorder signal isolation; ground scene only."""
from pathlib import Path
import sys,os,time,signal,subprocess,json,rosbag
out=Path(sys.argv[1])/'记录器退出验证_直接进程';out.mkdir(exist_ok=True);env=os.environ.copy();env['ROS_MASTER_URI']='http://localhost:11701'
with (out/'场景.log').open('w') as log:
 p=subprocess.Popen(['roslaunch','-p','11701','rotor_tm','editable_launch.launch','gui:=false','trajectory_node:=false','data_root:='+str(out),'experiment_name:=修复后关闭检查'],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 try:
  deadline=time.monotonic()+60
  while not list(out.glob('**/*.bag.active')):
   if p.poll() is not None or time.monotonic()>deadline:raise RuntimeError('Recorder did not start')
   time.sleep(.1)
  time.sleep(3)
 finally:
  os.killpg(p.pid,signal.SIGINT);p.wait(timeout=40)
bags=list(out.glob('**/*.bag'));active=list(out.glob('**/*.bag.active'))
result={'完整ROS包数':len(bags),'残留active数':len(active),'修复后真实场景正常关闭':len(bags)==1 and not active}
if bags:
 with rosbag.Bag(str(bags[0])) as b:result['实际记录消息数']=b.get_message_count()
(out/'关闭检查结果.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8');print(result)
if not result['修复后真实场景正常关闭']:sys.exit(2)
