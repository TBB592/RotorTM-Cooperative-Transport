"""Default convex virtual-force allocation; optional exact nonlinear inner-force constraints.
Native geometric inner loop is untouched. This is not a rotor allocation model.
"""
import time
import numpy as np
from scipy.optimize import minimize
class NormAllocator:
 def __init__(self,ratio=.98,cone=50.,minimum=1.,rate=500.):
  self.ratio=ratio;self.cone=cone;self.minimum=minimum;self.rate=rate;self.previous=None;self.records=[];self.last_failure=None
 def solve(self,A,w,bias,limits,reference,directions,dt=.01,force_model=None):
  tic=time.perf_counter();A,w,bias,limits,reference,q=[np.asarray(v,float) for v in [A,w,bias,limits,reference,directions]];n=len(limits)
  if A.shape!=(6,3*n) or w.shape!=(6,) or bias.shape!=(n,3) or q.shape!=(n,3) or reference.shape!=(n,3) or not np.isfinite(np.r_[A.ravel(),w,bias.ravel(),limits,reference.ravel(),q.ravel()]).all() or np.any(limits<=0) or dt<=0:raise ValueError('Invalid allocation data')
  self.last_failure=None
  def fail(kind,message,**extra):
   self.last_failure=dict(类型=kind,说明=message,输入=dict(A=A.tolist(),w=w.tolist(),bias=bias.tolist(),limits=limits.tolist(),reference=reference.tolist(),directions=q.tolist(),previous=None if self.previous is None else self.previous.tolist(),dt=float(dt),ratio=float(self.ratio),rate=float(self.rate),cone=float(self.cone),minimum=float(self.minimum)),**extra)
   if force_model is not None:self.last_failure['原生内环模型']=force_model.to_dict()
   raise RuntimeError(message)
  if self.previous is not None and force_model is None:
   gap=np.linalg.norm(self.previous+bias,axis=1)-self.rate*dt-self.ratio*limits
   if np.any(gap>1e-5):
    fail('预算与速率约束无交集','虚拟预算与速率约束无交集；增加优化迭代不能消除该次约束矛盾',**{'必要可行性越界_牛':gap.tolist()})
  q=q/np.linalg.norm(q,axis=1)[:,None];scale=float(np.mean(limits));b=bias/scale;cap=self.ratio*limits/scale;ref=reference.ravel()/scale
  old=None if self.previous is None else self.previous/scale;minimum=self.minimum/scale;rate=self.rate*dt/scale;c=np.cos(np.radians(self.cone))
  def predicted(mu):return mu+bias if force_model is None else force_model.vectors(mu)
  def margin(z):
   mu=z.reshape(n,3);projection=np.sum(q*mu,axis=1)
   out=[cap-np.linalg.norm(predicted(mu*scale),axis=1)/scale,projection-minimum,projection-c*np.linalg.norm(mu,axis=1)]
   if force_model is not None:out.append(force_model.projected(mu*scale)/scale)
   if old is not None:out.append(rate-np.linalg.norm(mu-old,axis=1))
   return np.concatenate(out)
  eq=lambda z:A@z-w/scale
  ell=max(float(np.linalg.norm(A[3:])/np.sqrt(2*n)),.1);S=np.diag([1.]*3+[1/ell]*3);C=S@A;d=S@w/scale
  constraints=[{'type':'ineq','fun':margin}];code=0;iterations=0
  if margin(ref).min()>=-1e-10 and np.linalg.norm(eq(ref))<1e-9:z=ref
  else:
   start=old.ravel() if old is not None else ref
   exact=minimize(lambda z:(.5*np.sum((z-ref)**2),z-ref),start,jac=True,method='SLSQP',constraints=constraints+[{'type':'eq','fun':eq,'jac':lambda z:A}],options={'maxiter':80,'ftol':1e-11})
   if exact.success and margin(exact.x).min()>=-1e-8 and np.linalg.norm(eq(exact.x))<1e-7:z=exact.x;code=1;iterations=exact.nit
   else:
    def cost(z):
     e=C@z-d;v=z-ref
     return .5*(e@e+1e-4*(v@v)),C.T@e+1e-4*v
    sol=minimize(cost,start,jac=True,method='SLSQP',constraints=constraints,options={'maxiter':150,'ftol':1e-10})
    if not sol.success or margin(sol.x).min()<-1e-7:fail('求解未通过','Constrained force allocation failed: '+str(sol.message),**{'最小归一化余量':float(margin(sol.x).min()),'说明补充':'未证明是数值收敛问题还是其他约束不可行；不伪造分配解'})
    z=sol.x;code=2;iterations=sol.nit
  mu=z.reshape(n,3)*scale;self.previous=mu.copy();achieved=A@mu.ravel();violation=max(0.,-float(margin(z).min())*scale)
  return dict(inner_model_enabled=force_model is not None,mu=mu,requested=w,achieved=achieved,residual=achieved-w,code=code,iterations=iterations,violation=violation,seconds=time.perf_counter()-tic,nominal_ratio=float(np.max(np.linalg.norm(predicted(mu),axis=1)/limits)),l1_budget_ratio=float('nan'))
