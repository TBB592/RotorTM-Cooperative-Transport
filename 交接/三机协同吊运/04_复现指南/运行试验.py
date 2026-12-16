from pathlib import Path
import sys,subprocess,os,argparse
root=Path(__file__).resolve().parents[3]/'第一阶段的代码2'
cli=argparse.ArgumentParser(description='离线仿真。复算前保留旧结果，首次记录不会被覆盖。')
cli.add_argument('任务',choices=['普通风廊','原测力失效','容错测力失效','全部容错','全部协同'])
task=cli.parse_args().任务
commands={'普通风廊':[['run_equilibrium.py','--group','开发验证','--index','0','--run']],
'原测力失效':[['run_equilibrium.py','--group','单项扰动','--index','5','--run']],
'容错测力失效':[['partial_trial.py','1']],
'全部容错':[['partial_trial.py',str(i)] for i in range(8)]+[['partial_report.py']],
'全部协同':[['run_equilibrium.py','--run'],['eq_report.py','同机基线','开发验证','冻结验证','消融','单项扰动','深预留','极限预留'],['eq_summary.py'],['eq_events.py']]}
env=dict(os.environ,OPENBLAS_NUM_THREADS='1',PYTHONUTF8='1')
failed=[]
for name,*args in commands[task]:
    if name=='partial_trial.py':
        import json
        meta=json.loads((root.parent/'报告/单绳容错_20261215/分组.json').read_text(encoding='utf8'))[int(args[0])]
        if list((root.parent/'数据/05_其他实验/单绳容错_20261215'/meta['名称']).glob('第0001次*/阶段统一验收.json')):
            print('保留已运行的首轮',meta['名称'])
            continue
    ret=subprocess.call([sys.executable,'-B','-u','tools/experiments/'+name,*args],cwd=root,env=env)
    if ret:failed.append([name,*args])
if failed:print('有任务未通过或执行异常，请查看对应日志',failed)
sys.exit(int(bool(failed)))
