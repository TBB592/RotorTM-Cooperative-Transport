"""Paired native-dynamics trials; preserve all outcomes."""
import sys,subprocess,concurrent.futures,json
from pathlib import Path
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file())
D=R.parent/'报告/测力闭环推进_20261114';D.mkdir(exist_ok=True)
def run(case):
 name,condition=case;label=name+'_'+condition
 cmd=[sys.executable,str(R/'synchronous_transport.py'),'--mission','mountain','--controller',name,'--condition',condition,'--seed','0','--profile','参数设置/重载张开队形研究配置/profile.json','--output-kind','测力闭环配对_20261114/'+label]
 with (D/(label+'.log')).open('w',encoding='utf-8') as f:result=subprocess.run(cmd,cwd=R,stdout=f,stderr=subprocess.STDOUT)
 return {'工况':label,'退出码':result.returncode,'命令':cmd}
if __name__=='__main__':
 records=[]
 with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
  for f in concurrent.futures.as_completed([pool.submit(run,(a,b)) for b in ['ideal','mass_bias','local_imu_delay'] for a in ['spread_integral','spread_force']]):
   records.append(f.result());(D/'配对运行索引.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8');print(records[-1],flush=True)
