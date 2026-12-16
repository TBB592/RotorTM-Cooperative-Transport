from pathlib import Path
import sys,subprocess,os,hashlib,json
here=Path(__file__).resolve().parent
root=here.parents[2]/'第一阶段的代码2'
env=dict(os.environ,OPENBLAS_NUM_THREADS='1',PYTHONUTF8='1')
for k,v in json.loads((root.parent/'报告/单绳容错_20261215/冻结.json').read_text(encoding='utf8')).items():
    if hashlib.sha256((root/k).read_bytes()).hexdigest()!=v:
        raise RuntimeError('源码或分组已改变 '+k)
for cmd in [['tools/experiments/run_equilibrium.py','--group','开发验证','--index','0'],
            ['-c',"import sys;sys.path.insert(0,'tools/experiments');import local_offline;local_offline.install();import synchronous_transport,partial_report;import matplotlib,yaml,PIL"],
            ['-m','unittest','discover','-s','tests','-p','test_equilibrium.py'],
            ['-m','unittest','discover','-s','tests','-p','test_partial_tension.py']]:
    subprocess.run([sys.executable,'-B',*cmd],cwd=root,env=env,check=True)
print('环境导入、冻结版本和控制器测试通过。尚未执行运输任务。')
