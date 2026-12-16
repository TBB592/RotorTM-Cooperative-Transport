"""Same six wind/noise pairs as the E9 hold-out. No E9 reserve layer."""
from margin_trials import ROOT, UNSEEN, KIND, spec, get_context
from reserve_trials import spec as original
import json


def paired(name):
    job=spec(name)
    job.output_kind=KIND+'/E8'+name
    job.case_config=original('复验1').case_config
    return job


def run_one(name):
    from synchronous_transport import run
    f,r=run(paired(name))
    print('FINISHED',name,f,r.get('最大位置误差_米'),r.get('异常'),flush=True)
    return r.get('统一验收通过',False)


if __name__=='__main__':
    import synchronous_transport
    with get_context('fork').Pool(6) as pool:
        success=pool.map(run_one,UNSEEN)
    print('验收汇总',dict(zip(UNSEEN,success)),flush=True)
    raise SystemExit(0 if all(success) else 1)
