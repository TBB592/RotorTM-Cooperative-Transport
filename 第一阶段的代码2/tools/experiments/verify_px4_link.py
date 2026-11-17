"""Actual PX4 executable/ native-hover sensor exchange; NOT transport validation."""
import sys,os,time,subprocess,socket,json,hashlib,signal
from pathlib import Path
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());sys.path.insert(0,str(R));import project_paths
import numpy as np

def main():
 sys.path.append('/root/px4-v1.15.4-venv/lib/python3.8/site-packages')
 from synchronous_transport import load_parameters,UpstreamPlant
 from sitl_interface import MavlinkHilBridge
 from datetime import datetime
 D=R.parent/'报告/阶段任务落实_20261114/PX4通信验证'/datetime.now().strftime('%H%M%S');D.mkdir(parents=True,exist_ok=False)
 build=Path('/mnt/f/workplace/RotorTM_SITL依赖/PX4-Autopilot/build/px4_sitl_default');binary=build/'bin/px4';instance=3;port=4560+instance
 with socket.socket() as sock:
  if sock.connect_ex(('127.0.0.1',port))==0:raise RuntimeError('Validation port already occupied')
 p,u=load_parameters(R/'参数设置/重载张开队形研究配置/profile.json');plant=UpstreamPlant(p,u)
 env=dict(os.environ,PX4_SIM_MODEL='none_iris');record={};process=None;link=None
 try:
  with (D/'PX4进程.log').open('w',encoding='utf-8') as log:
   process=subprocess.Popen([str(binary),'-i',str(instance),'-d',str(build/'etc')],cwd=D,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
   link=MavlinkHilBridge(port);start=time.monotonic();received=[]
   for step in range(2500):
    clock=step*.004;x=plant.state.copy();dx=plant.integration.consistent_rhs(clock,x)
    if step%5==0:
     from rotor_tm_utils import utilslib
     link.attitude_target(int((clock+1)*1000),utilslib.QuatToRot(x[19:23]),plant.model.uav_F[0],u[0].maxF)
    if step%250==0:link.offboard_heartbeat();link.request_attitude_stream()
    if step in [750,1250]:link.request_offboard()
    link.send_state(int((clock+1)*1e6),x[13:26],dx[16:19]);motors=link.receive(time.monotonic())
    if motors is not None:received.append([clock,*motors])
    plant.step(clock,.004)
    delay=start+(step+1)*.004-time.monotonic()
    if delay>0:time.sleep(delay)
   import csv
   with (D/'PX4返回执行器消息.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.writer(f);w.writerow(['物理时间_秒']+[f'通道{i+1}归一化输出' for i in range(8)]);w.writerows(received)
   record={'通过':link.counts.get('HIL_ACTUATOR_CONTROLS',0)>20,'固件':'PX4 v1.15.4','提交':'99c40407ffd7ac184e2d7b4b293f36f10fe561ef','固件SHA256':hashlib.sha256(binary.read_bytes()).hexdigest(),'实例':instance,'TCP端口':port,'接收消息数':link.counts,'控制目标走独立遥测通道':True,'姿态目标遥测帧数':link.counts.get('OFFBOARD_ATTITUDE_TARGET',0),'传感器帧数':2500,'边界':'仅单个标准Iris固件实例与原生重载悬停状态的消息连通性；未解锁、未把Iris电机输出接入重载对象，不能称为三机运输SITL通过。原生对象按平衡实际输入自由积分，无参考状态赋值。'}
 except Exception as exc:record={'通过':False,'异常':repr(exc)}
 finally:
  if process is not None and process.poll() is None:
   os.killpg(process.pid,signal.SIGTERM)
   try:process.wait(timeout=5)
   except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
  (D/'通信验收.json').write_text(json.dumps(record,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(record,ensure_ascii=False),flush=True)
 return 0 if record.get('通过') else 1
if __name__=='__main__':raise SystemExit(main())
