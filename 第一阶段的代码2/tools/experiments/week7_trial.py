"""Week 7 E = frozen D plus one feedback-only progress writer."""
from pathlib import Path
import sys,json
from unittest.mock import patch
import numpy as np
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
import accept_trial as original
from joint_segment import OUT as PRIOR
from accept_trial import digest,ROOT

import week7_progress
OUT=PRIOR.parent/'第七周在线调速_20261223'
DATA=ROOT.parent/'数据/05_其他实验'/OUT.name
base_trial=original.trial

def trial(seed,budget='原预留',level=100,index=0,variant='在线E'):
    if (budget,level,index,variant)!=('原预留',100,0,'在线E'):raise ValueError('仅正常动力')
    job,src=base_trial(seed,budget,level,index,variant)
    job.case_config['未知扰动控制']['在线进度']=week7_progress.DEFAULT.copy()
    return job,src

def run(seed):
    variant,module,level,index,budget='在线E','joint_flight',100,0,'原预留'
    import importlib,spread_formation,accept_control,joint_commands,blind_transport,synchronous_transport
    assert module=='joint_flight' and module.isidentifier() and module.startswith('joint_')
    mod=importlib.import_module(module)
    sensor=[];control=[]
    observe=blind_transport.Observer.observe
    command=synchronous_transport.ControlPolicy.command
    def record(self,clock,stamp,state,packet):
        assert not self.cartesian
        if packet is not None:assert packet.valid.all()
        sensor.append([clock,stamp,*state,*([np.nan]*5 if packet is None else [packet.source_time,packet.received_time,*packet.tension])])
        return observe(self,clock,stamp,state,packet)
    def request(self,feedback,mission,t,step,force_packet=None):
        u,m=command(self,feedback,mission,t,step,force_packet)
        control.append([t,self.filter.delay,*u,*m.ravel(),*self.last_mu.ravel()])
        return u,m
    with patch.object(original,'NAME',DATA.name),patch.object(original,'trial',trial),patch.object(accept_control,'choose',lambda _:week7_progress.Adaptive),patch.object(spread_formation,'commands',joint_commands.commands),patch.object(blind_transport.Observer,'observe',record),patch.object(synchronous_transport.ControlPolicy,'command',request):
        job,_=original.trial(seed,budget,level,index,variant)
        path=ROOT.parent/'数据/05_其他实验'/job.output_kind
        files=[Path(__file__),Path(original.__file__),Path(joint_commands.__file__),Path(mod.__file__),*getattr(mod,'FILES',[])]
        snapshot={p.name:p.read_bytes() for p in files}
        # Do not run another variant or edit controller code during a frozen batch.
        lock=json.loads((PRIOR/'整程配置.json').read_text(encoding='utf8'))
        assert lock['方案']=='裕度' and all(digest(ROOT/name)==h for name,h in lock['代码'].items())
        gov=Path(week7_progress.__file__)
        snapshot[gov.name]=gov.read_bytes()
        original.run(seed,budget,level,index,variant)
        settings=path/'验收设置.json'
        meta=json.loads(settings.read_text(encoding='utf8'))
        for name,src in snapshot.items():
            dst=path/'试验代码'/name
            dst.write_bytes(src)
            meta['附加代码'][name]=digest(dst)
        src=path/'反馈与请求.npz'
        np.savez(src,sensor=np.array(sensor),command=np.array(control))
        meta.update(控制模块='week7_progress.Adaptive',分组='E',内环=module,输入输出摘要=digest(src))
        settings.write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf8')
        res=json.loads(next(path.glob('第*/结果摘要.json')).read_text(encoding='utf8'))
        print(seed,res['最大位置误差_米'],res['异常'],flush=True)
if __name__=='__main__':
    run(int(sys.argv[1]))
