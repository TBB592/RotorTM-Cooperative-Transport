from pathlib import Path
import sys,json,numpy as np
from types import SimpleNamespace
r=Path('/mnt/f/空中合力/Git工作副本');c=r/'第一阶段的代码2';d=r/'报告/期限与能力修复_20261120';sys.path.insert(0,str(c));import project_paths
from norm_allocation import NormAllocator
original=NormAllocator.solve

def capture(self,A,w,bias,limits,reference,directions,dt=.01):
 old=None if self.previous is None else self.previous.copy()
 try:return original(self,A,w,bias,limits,reference,directions,dt)
 except Exception as exc:
  rate=self.rate*dt;cap=self.ratio*np.asarray(limits);bound=None if old is None else np.linalg.norm(old+np.asarray(bias),axis=1)-rate-cap
  record={'异常':repr(exc),'A':np.asarray(A).tolist(),'w':np.asarray(w).tolist(),'bias':np.asarray(bias).tolist(),'limits':np.asarray(limits).tolist(),'reference':np.asarray(reference).tolist(),'directions':np.asarray(directions).tolist(),'previous':None if old is None else old.tolist(),'dt':dt,'ratio':self.ratio,'rate':self.rate,'cone':self.cone,'minimum':self.minimum,'预算与速率必要可行性余量_正数即矛盾':None if bound is None else bound.tolist(),'解释':'由三角不等式：若norm(previous+bias)-rate*dt > ratio*limit，则范数预算与速率球无交集。非正不能证明其余约束可行。仅记录观测，不改输入或输出。'}
  (d/'805牛求解失败输入.json').write_text(json.dumps(record,ensure_ascii=False,indent=2),encoding='utf-8');raise
NormAllocator.solve=capture
from synchronous_transport import run
args=SimpleNamespace(controller='spread_constrained',condition='ideal',seed=0,dt=.005,laps=1,mission='basic',profile=str(c/'参数设置/期限与能力对照_20261120/能力敏感性_805牛/profile.json'),experiment=str(c/'参数设置/期限与能力对照_20261120/能力敏感性对照.json'),output_kind='期限与能力修复_20261120/诊断805牛')
out,result=run(args);print(out,repr(result.get('异常')),flush=True)
