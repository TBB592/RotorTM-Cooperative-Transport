from pathlib import Path
import sys,subprocess,concurrent.futures,json,os,shutil,hashlib
r=Path('/mnt/f/空中合力/Git工作副本');c=r/'第一阶段的代码2';d=r/'报告/内环能力协调_20261121';g=r/'数据/05_其他实验/内环能力协调_20261121';sys.path.insert(0,str(c));import project_paths
from assess_stage_completion import evaluate
root='参数设置/内环能力协调_20261121';base='参数设置/重载张开队形研究配置/profile.json';cases=[]
for controller in ['spread_integral','spread_inner_bounded']:
 cases.append((f'级联开发_山地_A位置1点0_绳向2_载荷姿态0点4_{controller}',controller,'ideal',0,base,root+'/A位置1点0_绳向2_载荷姿态0点4.json'))
for controller in ['spread_integral','spread_inner_bounded']:
 cases.append((f'级联开发_山地_B位置1点0_绳向2点5_载荷姿态0点4_{controller}',controller,'ideal',0,base,root+'/B位置1点0_绳向2点5_载荷姿态0点4.json'))
for controller in ['spread_integral','spread_inner_bounded']:
 cases.append((f'级联开发_山地_C位置1点0_绳向2点5_载荷姿态0点8_{controller}',controller,'ideal',0,base,root+'/C位置1点0_绳向2点5_载荷姿态0点8.json'))
records=[];env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MPLBACKEND='Agg')
def one(case):
 label,controller,condition,seed,profile,experiment=case;parent=g/label;done=sorted(parent.glob('第*/结果摘要.json')) if parent.exists() else []
 cmd=[sys.executable,str(c/'synchronous_transport.py'),'--mission',('mountain' if '山地' in label else 'basic'),'--controller',controller,'--condition',condition,'--seed',str(seed),'--profile',profile,'--experiment',experiment,'--output-kind','内环能力协调_20261121/'+label]
 ret=None
 if not done:
  with (d/(label+'.log')).open('w',encoding='utf-8') as f:ret=subprocess.run(cmd,cwd=c,env=env,stdout=f,stderr=subprocess.STDOUT).returncode
 done=sorted(parent.glob('第*/结果摘要.json'));v={'实验':label,'控制器':controller,'条件':condition,'种子':seed,'参数配置':profile,'命令':cmd,'退出码':ret}
 if done:
  f=done[-1].parent;v.update(目录=str(f),摘要=json.loads(done[-1].read_text(encoding='utf-8')))
  snapshot=f/'本轮参数文件快照';snapshot.mkdir(exist_ok=True)
  for src in (c/profile).parent.iterdir():
   if src.is_file():shutil.copy2(src,snapshot/src.name)
  try:v['验收']=evaluate(f)
  except Exception as exc:v['验收']={'通过':False,'异常':repr(exc)}
  (f/'实验说明.md').write_text('# 本轮实验\n\n'+json.dumps(v,ensure_ascii=False,indent=2)+'\n\n能力敏感性为研究假设，非厂家实测；固定期限组无额外保持。当前状态由原生积分产生，不改冻结物理模型。',encoding='utf-8')
 else:v['验收']={'通过':False,'异常':'无结果摘要，查看运行日志'}
 return v
with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
 for future in concurrent.futures.as_completed([pool.submit(one,v) for v in cases]):
  v=future.result();records.append(v);(d/'级联开发运行索引.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps({'实验':v['实验'],'通过':v['验收'].get('通过'),'异常':v.get('摘要',{}).get('异常'),'末3秒速度':v['验收'].get('终点验收',{}).get('末3秒最大速度_米每秒')},ensure_ascii=False),flush=True)
print('DONE',len(records),'PASS',sum(x['验收'].get('通过',False) for x in records),flush=True)
