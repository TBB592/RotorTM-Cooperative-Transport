from pathlib import Path
import subprocess,sys,os,json,concurrent.futures,hashlib,time
r=Path('/mnt/f/空中合力/Git工作副本');c=r/'第一阶段的代码2';d=r/'报告/终点稳定独立验证_20261120';g=r/'数据/05_其他实验/终点稳定独立验证_20261120'
sys.path.insert(0,str(c));import project_paths
from assess_stage_completion import evaluate
limit=int(sys.argv[1]) if len(sys.argv)>1 else 2
records=[]
env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',MPLBACKEND='Agg')
def one(seed,name):
 label=f'种子{seed}_{name}';base=g/label
 prev=sorted(base.glob('第*/结果摘要.json')) if base.exists() else []
 cmd=[sys.executable,str(c/'synchronous_transport.py'),'--mission','basic','--controller',name,'--condition','local_imu_delay','--seed',str(seed),'--profile','参数设置/重载张开队形研究配置/profile.json','--experiment','参数设置/阶段验证/独立噪声时延_稳定保持_20261120.json','--output-kind','终点稳定独立验证_20261120/'+label]
 if not prev:
  with (d/(label+'.log')).open('w',encoding='utf-8') as f:ret=subprocess.run(cmd,cwd=c,env=env,stdout=f,stderr=subprocess.STDOUT).returncode
 else:ret=None
 done=sorted(base.glob('第*/结果摘要.json'))
 result={'实验':label,'种子':seed,'控制器':name,'命令':cmd,'退出码':ret}
 if done:
  folder=done[-1].parent
  try:
   acceptance=evaluate(folder);cfg=json.loads((folder/'初始参数与来源.json').read_text(encoding='utf-8'));summary=json.loads(done[-1].read_text(encoding='utf-8'));result.update(目录=str(folder),验收=acceptance,摘要=summary,保持=cfg.get('稳定保持监测'))
   (folder/'实验说明.md').write_text('# 独立噪声时延稳定保持实验\n\n'+json.dumps({'种子':seed,'控制器':name,'保持':cfg.get('稳定保持监测'),'通过':acceptance['通过'],'说明':'新独立验证；旧固定时长失败保留，门槛不变；额外时间必须报告'},ensure_ascii=False,indent=2),encoding='utf-8')
  except Exception as exc:result['核查异常']=repr(exc)
 else:result['核查异常']='未生成结果摘要，查看本次日志'
 return result
with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
 for future in concurrent.futures.as_completed([pool.submit(one,s,n) for s in range(1000,1000+limit) for n in ['spread_integral','spread_constrained']]):
  v=future.result();records.append(v);(d/'本轮独立验证运行索引.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(dict([(k,v.get(k)) for k in ['实验','退出码','核查异常','保持']]+[('通过',v.get('验收',{}).get('通过'))]),ensure_ascii=False),flush=True)
print('DONE',len(records),'PASS',sum(v.get('验收',{}).get('通过',False) for v in records),flush=True)
