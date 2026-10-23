from pathlib import Path
import subprocess,sys,json,concurrent.futures,os
sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from data_paths import new_run_directory
root=Path(__file__).resolve().parents[2];out=new_run_directory(root.parent.parent/'数据','起飞核查');out.mkdir(exist_ok=True)
cases=['fast_nominal','slow_nominal','zero_thrust','limited_thrust','mass_mismatch','external_pulse','fast_nominal_h05']
def run(case):
 folder=out/case;folder.mkdir(exist_ok=True)
 with (folder/'run.log').open('w',encoding='utf-8') as log:
  result=subprocess.run([sys.executable,str(root/'experiments/stage1/audit_takeoff_case.py'),case],stdout=log,stderr=subprocess.STDOUT,env=dict(os.environ,ROTORTM_AUDIT_OUTPUT_DIR=str(out)))
 print(case,'returncode',result.returncode,flush=True);return case,result.returncode
with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:results=dict(pool.map(run,cases))
(out/'实验执行状态.json').write_text(json.dumps(results,indent=2));print(results)
if any(results.values()):raise RuntimeError('Some audit cases failed; inspect recorded data')
(out/'数据说明.md').write_text('# 起飞核查\n实验编号：'+out.name+'\n各工况名称与含义见其中文数据标记.json。None表示未发生，不得改记成功。\n',encoding='utf-8')
print('本次数据目录：'+str(out),flush=True)
