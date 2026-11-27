from pathlib import Path
import sys,json,csv,numpy as np
r=Path(r'F:\空中合力\Git工作副本');c=r/'第一阶段的代码2';sys.path.insert(0,str(c));import project_paths
from norm_allocation import NormAllocator
from constrained_allocation import wrench_matrix
rho=np.array([[1.,-.5,-.5],[0,np.sqrt(3)/2,-np.sqrt(3)/2],[.5,.5,.5]]);A=wrench_matrix(np.eye(3),rho);radial=rho[:2].T/np.linalg.norm(rho[:2].T,axis=1)[:,None];ref=np.column_stack([200*radial,np.full(3,150.)]);bias=np.tile([0.,0.,637.65],(3,1));limits=np.full(3,820.);q=ref/np.linalg.norm(ref,axis=1)[:,None];w=A@ref.ravel();v=NormAllocator().solve(A,w,bias,limits,ref,q)
result={'性质':'静态虚拟受力分配数学验证，不是三机动态运输或实机实验','请求载荷合力矩':w.tolist(),'原请求每机名义合力范数_牛':np.linalg.norm(ref+bias,axis=1).tolist(),'分配后每机名义合力范数_牛':np.linalg.norm(v['mu']+bias,axis=1).tolist(),'约束预算_牛':(.98*limits).tolist(),'求解模式码':v['code'],'请求与实现合力矩残差':v['residual'].tolist(),'最大不等式越界_牛':v['violation'],'分配改变范数_牛':float(np.linalg.norm(v['mu']-ref)),'原请求虚拟力':ref.tolist(),'分配后虚拟力':v['mu'].tolist()};assert v['code']==1 and np.linalg.norm(v['residual'])<1e-5 and v['violation']<1e-5
p=r/'报告/期限与能力修复_20261120/约束激活静态分配验证.json';p.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(result,ensure_ascii=False,indent=2))
