"""Run a finite, explicitly scoped comparison. Never labels a global optimum."""
import json
from types import SimpleNamespace
from synchronous_transport import run
from literature_basis import BASE


if __name__=='__main__':
    root=BASE.parent/'数据/控制算法对照'
    records=[]
    for name in ['geometric','integral','mpc']:
        for condition in ['ideal','mass_bias','sensor_delay']:
            args=SimpleNamespace(controller=name,condition=condition,seed=0,dt=.005,laps=1)
            folder,result=run(args)
            records.append({'目录':folder.name,**result})
            (root/'本轮对照索引.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')
    (root/'本轮对照结果.md').write_text('# 有限候选对照\n\n同一原始模型、相同参考与物理时间，所有候选均施加同样的总推力裁剪。每工况一个种子，尚非统计可靠性证明；平动MPC不是完整耦合NMPC。\n\n```json\n'+json.dumps(records,ensure_ascii=False,indent=2)+'\n```\n',encoding='utf-8')
