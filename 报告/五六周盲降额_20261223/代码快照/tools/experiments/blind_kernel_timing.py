"""Controller timing on captured sensor inputs with no plant, validate all returned requests."""
import sys,importlib,json,gc,platform
from unittest.mock import patch
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
import numpy as np
from joint_segment import DATA,ROOT
from blind_grade_trial import OUT
from plan_timing import measure,read_inputs,digest
from plan_grade_report import meta,save

def run(variant,seed,fast,batch):
    import equilibrium,spread_formation,joint_commands
    import blind_kernels
    import blind_fast,cable_damping,synchronous_transport
    if variant=='D':
        inp,expected,_=read_inputs('单进程计时输入')
        factory=equilibrium.EquilibriumTeam
        assert seed==7246
    else:
        path=DATA/variant/f'{seed}_原预留_100_0'
        cfg=meta(path,'验收设置')
        factory=importlib.import_module(cfg['控制模块']).choose(variant)
        assert digest(path/'反馈与请求.npz')==cfg['输入输出摘要']
        with np.load(path/'反馈与请求.npz') as z:inp,expected=z['sensor'],z['command']
        assert len(inp)==len(expected)==25301
    with patch.object(synchronous_transport,'assemble_feedback',blind_kernels.feedback if fast else synchronous_transport.assemble_feedback),patch.object(joint_commands,'NativeInnerForceModel',blind_kernels.Model if fast else joint_commands.NativeInnerForceModel),patch.object(equilibrium,'EquilibriumTeam',blind_fast.Fast if fast else factory),patch.object(synchronous_transport,'DelayedStateFilter',blind_fast.Together if fast else synchronous_transport.DelayedStateFilter),patch.object(cable_damping,'tension_map',blind_fast.save_map if fast else cable_damping.tension_map),patch.object(spread_formation,'commands',joint_commands.commands):
        measure(inp[:30],'候选')
        gc.collect()
        gc.disable()
        try:a,y=measure(inp,'候选')
        finally:gc.enable()
    d=np.abs(y-expected[:,2:]).max(axis=0)
    dest=OUT/batch
    dest.mkdir(exist_ok=True,parents=True)
    stem=f'{variant}_{seed}_'+('数值核' if fast else '冻结精简')
    assert not (dest/(stem+'.csv')).exists()
    np.savetxt(dest/(stem+'.csv'),a,delimiter=',',fmt='%.9g',encoding='utf-8-sig',comments='',
            header='任务秒,控制段毫秒,参考毫秒,观测毫秒,分配含预算毫秒,边界求解毫秒,姿态预算毫秒,末级余量毫秒,边界求解调用,检查面数或回退,指令毫秒,含记录毫秒')
    row=dict(方案=stem,周期数=len(a),平均毫秒=a[:,1].mean(),P99毫秒=np.percentile(a[:,1],99),
             最大毫秒=a[:,1].max(),超10毫秒数=int((a[:,1]>10.).sum()),含记录超10毫秒数=int((a[:,11]>10.).sum()),
             推力最大差牛=d[:3].max(),力矩最大差牛米=d[3:12].max(),目标绳力最大分量差牛=d[12:].max(),系统=platform.platform())
    print(row,flush=True)
    save(dest/(stem+'汇总.csv'),[row])
    np.testing.assert_allclose(y,expected[:,2:],atol=1.e-7,rtol=0.)
if __name__=='__main__':run(sys.argv[1],int(sys.argv[2]),int(sys.argv[3]),sys.argv[4])
