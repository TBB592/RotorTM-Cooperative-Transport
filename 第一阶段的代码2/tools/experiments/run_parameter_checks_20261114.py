import subprocess,sys,concurrent.futures,json
from pathlib import Path
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());D=R.parent/'报告/验证推进_20261114'
base='参数设置/重载张开队形研究配置/profile.json'
cases=[('已知绳长6米',['--profile','参数设置/验证工况_20261114/已知绳长6米/profile.json']),('未知机体惯量增加30%',['--profile',base,'--plant-profile','参数设置/验证工况_20261114/未知机体惯量增加30%/profile.json'])]
def run(case):
 label,extra=case;cmd=[sys.executable,str(R/'synchronous_transport.py'),'--mission','mountain','--controller','spread_integral','--condition','ideal','--output-kind','参数敏感性_20261114/'+label]+extra
 with (D/(label+'.log')).open('w',encoding='utf-8') as f:p=subprocess.run(cmd,cwd=R,stdout=f,stderr=subprocess.STDOUT)
 return {'case':label,'exit_code':p.returncode,'command':cmd}
if __name__=='__main__':
 with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:records=list(pool.map(run,cases))
 (D/'参数实验索引.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8');print(records)
