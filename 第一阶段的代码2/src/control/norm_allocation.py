"""Convex virtual-force allocation with Euclidean (not L1) budgets.
Native geometric inner loop is untouched. This is not a rotor allocation model.
"""
import time
import numpy as np
from scipy.optimize import minimize
class NormAllocator:
 def __init__(self,ratio=.98,cone=50.,minimum=1.,rate=500.):
  self.ratio=ratio;self.cone=cone;self.minimum=minimum;self.rate=rate;self.previous=None;self.records=[]
 def solve(self,A,w,bias,limits,reference,directions,dt=.01):
  tic=time.perf_counter();A,w,bias,limits,reference,q=[np.asarray(v,float) for v in [A,w,bias,limits,reference,directions]];n=len(limits)
  if A.shape!=(6,3*n) or w.shape!=(6,) or bias.shape!=(n,3) or q.shape!=(n,3) or reference.shape!=(n,3) or not np.isfinite(np.r_[A.ravel(),w,bias.ravel(),limits,reference.ravel(),q.ravel()]).all() or np.any(limits<=0) or dt<=0:raise ValueError('Invalid allocation data')
  q=q/np.linalg.norm(q,axis=1)[:,None];scale=float(np.mean(limits));b=bias/scale;cap=self.ratio*limits/scale;ref=reference.ravel()/scale
  old=None if self.previous is None else self.previous/scale;minimum=self.minimum/scale;rate=self.rate*dt/scale;c=np.cos(np.radians(self.cone))
  def margin(z):
   mu=z.reshape(n,3);projection=np.sum(q*mu,axis=1)
   out=[cap-np.linalg.norm(mu+b,axis=1),projection-minimum,projection-c*np.linalg.norm(mu,axis=1)]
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
    if not sol.success or margin(sol.x).min()<-1e-7:raise RuntimeError('Constrained force allocation failed: '+str(sol.message))
    z=sol.x;code=2;iterations=sol.nit
  mu=z.reshape(n,3)*scale;self.previous=mu.copy();achieved=A@mu.ravel();violation=max(0.,-float(margin(z).min())*scale)
  return dict(mu=mu,requested=w,achieved=achieved,residual=achieved-w,code=code,iterations=iterations,violation=violation,seconds=time.perf_counter()-tic,nominal_ratio=float(np.max(np.linalg.norm(mu+bias,axis=1)/limits)),l1_budget_ratio=float('nan'))
