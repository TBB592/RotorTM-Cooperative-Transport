"""Run isolated ROS experiments, two at a time; never turn a failure into success."""
from pathlib import Path
import os,sys,json,subprocess,signal,concurrent.futures,hashlib
root=Path(__file__).resolve().parents[2];folder=Path(sys.argv[1]);cases=json.loads((folder/(sys.argv[2] if len(sys.argv)>2 else '实验清单.json')).read_text(encoding='utf-8'))
files=list(root.rglob('*.py'))+list(root.rglob('*.launch'))+list(root.rglob('*.yaml'))
(folder/('源码SHA256_'+(Path(sys.argv[2]).stem if len(sys.argv)>2 else '主实验')+'.json')).write_text(json.dumps({str(f.relative_to(root)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files},ensure_ascii=False,indent=2),encoding='utf-8')
def run(item):
 idx,case=item;out=folder/case['name'];out.mkdir(parents=True,exist_ok=True);port=(11601 if sys.argv[2]=='追加实验清单.json' else 11501)+idx if len(sys.argv)>2 else 11401+idx;env=os.environ.copy();env['ROS_MASTER_URI']='http://localhost:%d'%port
 args=['roslaunch','-p',str(port),'rotor_tm','editable_launch.launch','gui:=false','trajectory_node:=false','handover_duration:='+str(case['blend']),'data_root:='+str(out/'原始消息'),'experiment_name:='+case['name']]
 if case.get('load'):
  load=str(folder/(case['load']+'载荷.yaml'));mechanism=str(folder/(case['load']+'吊点.yaml'))
  args+=['payload_params_path:='+load,'mechanism_params_path:='+mechanism]
  if case.get('nominal'):args+=['nominal_payload_params_path:='+load,'nominal_mechanism_params_path:='+mechanism]
 if case.get('noise'):args+=['sensor_seed:='+str(case['seed']),'sensor_delay:='+str(case.get('delay',.02)),'position_noise:=0.002','velocity_noise:=0.005','attitude_noise:=0.001','omega_noise:=0.002','force_noise:=0.01']
 if case.get('delay') and not case.get('noise'):args+=['sensor_delay:='+str(case['delay'])]
 if (out/'中文原始采样.csv').exists():raise FileExistsError('Existing run data; choose a new folder, never overwrite')
 (out/'启动参数.json').write_text(json.dumps(args,ensure_ascii=False,indent=2),encoding='utf-8')
 with (out/'场景启动.log').open('w') as log,(out/'任务.log').open('w') as task:
  scene=subprocess.Popen(args,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  try:
   p=subprocess.run([sys.executable,str(root/'experiments/stage1/verify_stage1_completion.py'),str(out),json.dumps(case,ensure_ascii=False)],env=env,stdout=task,stderr=subprocess.STDOUT,timeout=850)
   code=p.returncode
  except Exception as e:code=-1;(out/'调度异常.txt').write_text(repr(e))
  finally:
   os.killpg(scene.pid,signal.SIGINT)
   try:scene.wait(timeout=35)
   except subprocess.TimeoutExpired:os.killpg(scene.pid,signal.SIGTERM);scene.wait(timeout=10)
 print(case['name'],'exit',code,flush=True);return {'name':case['name'],'exit':code}
with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:results=list(pool.map(run,enumerate(cases)))
(folder/(Path(sys.argv[2]).stem+'状态.json' if len(sys.argv)>2 else '批次状态.json')).write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
