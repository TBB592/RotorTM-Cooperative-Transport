"""Follow-up experiment. Retain E11 and E12 trials and all their logs."""
import sys
from pathlib import Path
import hashlib
import json
from unittest.mock import patch
if sys.platform=='win32' and __name__=='__main__':
    from local_offline import install
    install()
import robust_trial as previous
from robust_trial import DATA,OUT,ROOT,checked_profile

groups=[dict(g,版本=13,名称=g['名称'].replace('_E12','_E13')) for g in previous.groups[1::2]]

def spec(index):
    job=previous.spec(index*2+1)
    job.output_kind=previous.KIND+'/'+groups[index]['名称']
    job.case_config['未知扰动控制']['版本']=13
    return job

def run_one(i):
    import mountain_profile,partial_tension,window_tension,matched_tension
    from synchronous_transport import run
    job=spec(i)
    r=groups[i]
    if list((DATA/r['名称']).glob('第*')):
        raise FileExistsError(r['名称'])
    observer=matched_tension.MatchedObserver
    files=[Path(m.__file__) for m in (previous,partial_tension,window_tension,matched_tension)]+[Path(__file__)]
    sources={f.name:f.read_bytes() for f in files}
    with patch.object(mountain_profile,'configure_case',checked_profile(mountain_profile.configure_case)), \
         patch.object(partial_tension,'PartialObserver',observer):
        folder,result=run(job)
    folder=Path(folder)
    for name,data in sources.items():
        (folder/name).write_bytes(data)
    record=dict(试验=r,观测器=observer.__name__,名义基准说明='实际惯量见实际生效参数',
                SHA256={n:hashlib.sha256(d).hexdigest() for n,d in sources.items()})
    (folder/'角冲量试验.json').write_text(json.dumps(record,ensure_ascii=False,indent=2),encoding='utf8')
    print('FINISHED',r['名称'],result.get('最大位置误差_米'),result.get('异常'),result.get('统一验收通过'),flush=True)

if __name__=='__main__':
    i=int(sys.argv[1])
    if not 0<=i<len(groups):raise IndexError(i)
    run_one(i)
