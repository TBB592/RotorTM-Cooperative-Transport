"""Run explicit paired cases via existing CLI; retain every result and log."""
import sys,json,subprocess,concurrent.futures
from pathlib import Path
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file())
D=R.parent/'报告/验证推进_20261114';D.mkdir(parents=True,exist_ok=True)
cases=[(a,b,s) for a in ['spread_geometric','spread_integral'] for b,s in [('ideal',0),('mass_bias',0),('local_imu_delay',0),('local_imu_delay',1)]]
def execute(case):
 a,b,s=case;label=a+'_'+b+'_seed'+str(s)
 cmd=[sys.executable,str(R/'synchronous_transport.py'),'--mission','mountain','--controller',a,'--condition',b,'--seed',str(s),'--profile','参数设置/重载张开队形研究配置/profile.json','--output-kind','山地配对验证_20261114/'+label]
 with (D/(label+'.log')).open('w',encoding='utf-8') as out:
  result=subprocess.run(cmd,cwd=R,stdout=out,stderr=subprocess.STDOUT)
 return {'case':label,'exit_code':result.returncode,'command':cmd}
if __name__=='__main__':
 records=[]
 with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
  for f in concurrent.futures.as_completed([pool.submit(execute,c) for c in cases]):
   records.append(f.result());(D/'运行索引.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(records[-1],ensure_ascii=False),flush=True)
