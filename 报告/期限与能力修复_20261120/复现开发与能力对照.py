from pathlib import Path
import sys,subprocess,concurrent.futures,json,os,shutil,hashlib
r=Path('/mnt/f/空中合力/Git工作副本');c=r/'第一阶段的代码2';d=r/'报告/期限与能力修复_20261120';g=r/'数据/05_其他实验/期限与能力修复_20261120';sys.path.insert(0,str(c));import project_paths
from assess_stage_completion import evaluate
base='参数设置/重载张开队形研究配置/profile.json';root='参数设置/期限与能力对照_20261120';cases=[]
for seed in range(2000,2003):
 for title,profile in [('原增益',base)]+[(n,root+'/'+n+'/profile.json') for n in ['临界阻尼_保留位置增益','临界阻尼_位置频率2点5','临界阻尼_位置频率3点5']]:cases.append((f'固定12秒_种子{seed}_{title}','spread_integral','local_imu_delay',seed,profile,root+'/固定12秒开发集.json'))
for cap in [805,810,820]:
 for controller in ['spread_integral','spread_constrained']:cases.append((f'能力{cap}牛_{controller}',controller,'ideal',0,root+'/能力敏感性_'+str(cap)+'牛/profile.json',root+'/能力敏感性对照.json'))
records=[];env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MPLBACKEND='Agg')
def one(case):
 label,controller,condition,seed,profile,experiment=case;parent=g/label;done=sorted(parent.glob('第*/结果摘要.json')) if parent.exists() else []
 cmd=[sys.executable,str(c/'synchronous_transport.py'),'--mission','basic','--controller',controller,'--condition',condition,'--seed',str(seed),'--profile',profile,'--experiment',experiment,'--output-kind','期限与能力修复_20261120/'+label]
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
  v=future.result();records.append(v);(d/'开发集与能力运行索引.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps({'实验':v['实验'],'通过':v['验收'].get('通过'),'异常':v.get('摘要',{}).get('异常'),'末3秒速度':v['验收'].get('终点验收',{}).get('末3秒最大速度_米每秒')},ensure_ascii=False),flush=True)
print('DONE',len(records),'PASS',sum(x['验收'].get('通过',False) for x in records),flush=True)
