"""One named RotorTM offline run. Run with -X utf8 on Windows."""
import sys
from pathlib import Path
import json
if sys.platform=='win32':
    from local_offline import install
    install()
from margin_trials import spec as base, ROOT
from synchronous_transport import run
KIND='协同抗扰_20261215'
OUT=ROOT.parent/'报告'/KIND

def spec(plan,index):
    variant=json.loads((OUT/(plan+'.json')).read_text(encoding='utf8'))[index]
    job=base(variant['工况'])
    job.seed,job.wind_seed=variant['种子']
    job.output_kind=KIND+'/'+plan+'/'+variant['名称']
    cfg=job.case_config['未知扰动控制']
    if '平衡分配' in variant:
        cfg.update(版本=10,平衡分配=variant['平衡分配'])
    return job

if __name__=='__main__':
    job=spec(sys.argv[1],int(sys.argv[2]))
    folder,result=run(job)
    print('FINISHED',job.output_kind,result.get('最大位置误差_米'),result.get('异常'),result.get('统一验收通过'),flush=True)
    raise SystemExit(0 if result.get('统一验收通过') else 1)
