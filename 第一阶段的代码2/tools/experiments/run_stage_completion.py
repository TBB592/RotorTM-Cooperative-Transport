"""Fixed validation cases and 30 paired noise seeds; all runs preserved."""
import sys,subprocess,json,concurrent.futures,argparse
from pathlib import Path
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());D=R.parent/'报告/阶段任务落实_20261114';D.mkdir(exist_ok=True)
def run(case):
 label,name,condition,seed,exp,mission=case
 cmd=[sys.executable,str(R/'synchronous_transport.py'),'--mission',mission,'--controller',name,'--condition',condition,'--seed',str(seed),'--profile','参数设置/重载张开队形研究配置/profile.json','--experiment',str(R/'参数设置/阶段验证'/exp),'--output-kind','阶段补齐_20261114/'+label]
 with (D/(label+'.log')).open('w',encoding='utf-8') as f:v=subprocess.run(cmd,cwd=R,stdout=f,stderr=subprocess.STDOUT)
 return {'实验':label,'退出码':v.returncode,'命令':cmd}
if __name__=='__main__':
 ap=argparse.ArgumentParser();ap.add_argument('--resume',action='store_true');ap.add_argument('--workers',type=int,default=2);ap.add_argument('--stable',action='store_true');ap.add_argument('--statistics',action='store_true');ap.add_argument('--mountain',action='store_true');args=ap.parse_args()
 if args.stable:cases=[(n+'_稳定保持_'+a,a,'ideal',0,n+'_稳定保持.json','basic') for n in ['标称起停','偏心悬停','偏心起停','增重验证','绳长验证','惯量验证','未知增重验证','初始扰动验证','执行器验证_级联设计'] for a in ['spread_integral','spread_constrained']]
 elif args.statistics:cases=[(f'配对种子{s:02d}_{a}',a,'local_imu_delay',s,'统计_状态噪声时延.json','basic') for s in range(30) for a in ['spread_integral','spread_constrained']]
 elif args.mountain:cases=[('山地_'+a,a,'local_imu_delay',0,'执行器验证_带宽设计.json','mountain') for a in ['spread_integral','spread_constrained']]
 else:cases=[(n+'_'+a,a,'ideal',0,n+'.json','basic') for n in ['标称起停','偏心悬停','偏心起停','增重验证','绳长验证','惯量验证','未知增重验证','初始扰动验证','执行器验证'] for a in ['spread_integral','spread_constrained']]
 records=[];index='稳定保持运行索引.json' if args.stable else '统计运行索引.json' if args.statistics else '山地运行索引.json' if args.mountain else '基础运行索引.json'
 if args.resume:
  pending=[]
  for case in cases:
   label=case[0];parent=R.parent/'数据/05_其他实验/阶段补齐_20261114'/label
   finished=sorted(parent.glob('第*/结果摘要.json')) if parent.exists() else []
   if finished:
    records.append({'实验':label,'恢复时已有完整输出':str(finished[-1].parent),'退出码':1 if json.loads(finished[-1].read_text(encoding='utf-8')).get('异常') else 0})
   else:
    logfile=D/(label+'.log')
    if logfile.exists():
     import datetime
     logfile.rename(D/(label+'_重启前中断_'+datetime.datetime.now().strftime('%H%M%S')+'.log'))
    pending.append(case)
  cases=pending
  print('恢复：已有',len(records),'待运行',len(cases),flush=True)
 with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as pool:
  for f in concurrent.futures.as_completed([pool.submit(run,c) for c in cases]):
   records.append(f.result());(D/index).write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8');print(records[-1]['实验'],records[-1]['退出码'],flush=True)
