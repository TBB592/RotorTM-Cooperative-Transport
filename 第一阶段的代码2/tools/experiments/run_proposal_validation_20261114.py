"""Auxiliary seeded-obstacle demo and same-filter ablations."""
import sys,subprocess,json,concurrent.futures
from pathlib import Path
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());D=R.parent/'报告/开题对照与自查_20261114/修正外力接口批次';D.mkdir(exist_ok=True)
cases=[('spread_integral','ideal',0)]+[(a,'local_imu_delay',seed) for seed in [0,1] for a in ['spread_filtered','spread_integral']]
def run(case):
 a,b,seed=case;label=a+'_'+b+'_seed'+str(seed);cmd=[sys.executable,str(R/'synchronous_transport.py'),'--mission','mountain','--controller',a,'--condition',b,'--seed',str(seed),'--profile','参数设置/重载张开队形研究配置/profile.json','--output-kind','开题对照_随机圆柱_物理外力校正_20261114/'+label]
 with (D/(label+'.log')).open('w',encoding='utf-8') as f:v=subprocess.run(cmd,cwd=R,stdout=f,stderr=subprocess.STDOUT)
 return {'工况':label,'退出码':v.returncode,'命令':cmd}
if __name__=='__main__':
 records=[]
 with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
  for f in concurrent.futures.as_completed([pool.submit(run,c) for c in cases]):
   records.append(f.result());(D/'运行索引.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(records[-1],ensure_ascii=False),flush=True)
