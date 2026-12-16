"""Fixed uncertainty budgets. No active motor index or plant ratios read by the controller."""
from local_mission import spec as normal, run,OUT
import sys
import json


def spec(plan,index):
    job=normal(plan,index)
    h={'深预留':.101,'极限预留':.151}[plan]
    job.case_config['未知扰动控制']['余量控制']['预留比例']=h
    return job

if __name__=='__main__':
    job=spec(sys.argv[1],int(sys.argv[2]))
    folder,result=run(job)
    print('FINISHED',job.output_kind,result.get('最大位置误差_米'),result.get('异常'),result.get('统一验收通过'),flush=True)
    raise SystemExit(0 if result.get('统一验收通过') else 1)
