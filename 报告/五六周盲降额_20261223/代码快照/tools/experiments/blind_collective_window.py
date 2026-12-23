"""Paired native windows reusing fixed-route D and its prewind state for each measurement seed."""
import sys,json
from pathlib import Path
from unittest.mock import patch
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
import accept_segment as seg
from accept_trial import ROOT
DATA=ROOT.parent/'数据/05_其他实验/五六周盲降额_20261223'
OUT=ROOT.parent/'报告/五六周盲降额_20261223'

def run(seed,noise,name,batch):
    assert name.isalnum() and batch.isalnum()
    orig=seg.trial
    def job(*args):
        task,src=orig(noise,'保守九成',90,1,name)
        return task,src
    modules=[Path(__file__)]
    choose=seg.accept_control.choose
    if name!='前导':
        import blind_collective as joint_team
        modules.extend(joint_team.FILES)
        import spread_formation,joint_commands
        spread_formation.commands=joint_commands.commands
        modules.append(Path(joint_commands.__file__))
        modules.append(Path(joint_team.__file__))
        choose=joint_team.choose
    case=f'{batch}测{noise}'
    dest=DATA/case/f'{seed}_保守九成_{name}'
    with patch.object(seg,'DATA',DATA),patch.object(seg,'trial',job),patch.object(seg,'frozen',lambda _:seg_frozen(noise)),patch.object(seg.accept_control,'choose',choose),patch.dict(seg.accept_control.PRELOAD,{name:seg.accept_control.PRELOAD['前导']}),patch.dict(seg.accept_control.RECOVERY,{name:seg.accept_control.RECOVERY['前导']}):
        seg.run(seed,name,'保守九成',case)
    for p in modules:(dest/p.name).write_bytes(p.read_bytes())
    (dest/'配对.json').write_text(json.dumps(dict(风场=seed,测量种子=noise-1141,初态来源=noise,方案=name),ensure_ascii=False),encoding='utf8')

seg_frozen=seg.frozen
if __name__=='__main__':run(int(sys.argv[1]),int(sys.argv[2]),*sys.argv[3:])
