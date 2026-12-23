"""Development-only matched trial. Keep E10 and upstream frozen."""
import sys
from pathlib import Path
import hashlib
import json
from contextlib import redirect_stdout
from unittest.mock import patch
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
from plan_grade import base, DATA, NAME
import equilibrium,plan_lag

def run(seed,batch):
    if not batch.isalnum():raise ValueError(batch)
    job,src=base.spec(seed,'D')
    job.output_kind=f'{NAME}/{batch}/{seed}'
    dest=DATA/batch/str(seed)
    dest.parent.mkdir(exist_ok=True,parents=True)
    with (dest.parent/(str(seed)+'.log')).open('x',encoding='utf8') as f,redirect_stdout(f), \
            patch.object(equilibrium,'EquilibriumTeam',plan_lag.LagTeam), \
            patch.object(base,'spec',return_value=(job,src)):
        base.run_one(seed,'D')
    files={}
    for p in (Path(__file__),Path(plan_lag.__file__),Path(__file__).with_name('plan_grade.py')):
        code=p.read_bytes()
        (dest/'试验代码'/p.name).write_bytes(code)
        files[p.name]=hashlib.sha256(code).hexdigest()
    (dest/'附加模块摘要.json').write_text(json.dumps(files,indent=2),encoding='utf8')

if __name__=='__main__':
    run(int(sys.argv[1]),sys.argv[2])
