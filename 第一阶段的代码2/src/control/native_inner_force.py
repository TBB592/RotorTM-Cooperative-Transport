"""Exact algebraic prediction of pinned native control requests, not plant dynamics."""
import numpy as np
from norm_allocation import NormAllocator

def hat(v):
 x,y,z=np.asarray(v).ravel();return np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])

class NativeInnerForceModel:
 def __init__(self,projectors,direction_terms,offsets,body_axes):
  self.P,self.D,self.b,self.axes=[np.asarray(x,float).copy() for x in [projectors,direction_terms,offsets,body_axes]]
  n=len(self.b)
  if self.P.shape!=(n,3,3) or self.D.shape!=(n,3,3) or self.b.shape!=(n,3) or self.axes.shape!=(n,3) or not np.isfinite(np.r_[self.P.ravel(),self.D.ravel(),self.b.ravel(),self.axes.ravel()]).all():raise ValueError('Invalid native force model')
 @classmethod
 def from_feedback(cls,qd,attach,vehicles):
  Ps=[];Ds=[];bs=[];axes=[]
  for i,u in enumerate(vehicles):
   xi=np.asarray(qd[i]['xi']).ravel();xdot=np.asarray(qd[i]['xidot']).ravel();P=np.asarray(qd[i]['xixiT']);H=hat(xi);w=np.cross(xi,xdot);a=np.asarray(attach)[:,i]
   Ps.append(P);Ds.append(-u.mass*u.l*H@u.Kxi@H)
   bs.append(u.mass*u.l*(w@w)*xi+u.mass*P@a-u.mass*H@H@a-u.mass*u.l*H@u.Kw@w);axes.append(np.asarray(qd[i]['rot'])[:,2])
  return cls(Ps,Ds,bs,axes)
 def vectors(self,mu):
  mu=np.asarray(mu,float).reshape(self.b.shape)
  # Trial points may be infeasible at zero. Positive projection rejects zero at acceptance.
  n=mu/np.maximum(np.linalg.norm(mu,axis=1)[:,None],1e-9)
  return np.einsum('nij,nj->ni',self.P,mu)+np.einsum('nij,nj->ni',self.D,n)+self.b
 def projected(self,mu):return np.sum(self.vectors(mu)*self.axes,axis=1)
 def to_dict(self):return dict(P=self.P.tolist(),D=self.D.tolist(),b=self.b.tolist(),body_axes=self.axes.tolist())

class InnerAwareAllocator(NormAllocator):
 def __init__(self,**settings):super().__init__(**settings);self.force_model=None
 def set_context(self,qd,attach,vehicles):self.force_model=NativeInnerForceModel.from_feedback(qd,attach,vehicles)
 def solve(self,*args,**kwargs):
  if self.force_model is None:raise ValueError('Native inner force context required')
  return super().solve(*args,force_model=self.force_model,**kwargs)
 def verify_outputs(self,mu,forces):
  error=float(np.max(abs(self.force_model.projected(mu)-np.asarray(forces))))
  self.last['inner_prediction_error']=error
  if error>1e-6:raise RuntimeError('Native inner request prediction mismatch: '+str(error))


def small_box_least_squares(C,target,lower,upper):
 """Enumerate bound/free faces. Exact bounded-LS optimum for small teams.

 Positive reference regularization makes the free-face least squares unique.
 This is exponential in team size, intended for the project's three/four UAVs.
 """
 from itertools import product
 C,target,lower,upper=[np.asarray(v,float) for v in [C,target,lower,upper]];n=len(lower);best=None;best_cost=np.inf;faces=0
 for state in product((-1,0,1),repeat=n):
  state=np.asarray(state);free=state==0;fixed=~free;x=np.zeros(n);x[state==-1]=lower[state==-1];x[state==1]=upper[state==1]
  if not np.isfinite(x[fixed]).all():continue
  if free.any():x[free]=np.linalg.lstsq(C[:,free],target-C[:,fixed]@x[fixed],rcond=None)[0]
  if np.any(x<lower-1e-7) or np.any(x>upper+1e-7):continue
  x=np.clip(x,lower,upper);error=C@x-target;cost=float(error@error);faces+=1
  if cost<best_cost:best,best_cost=x.copy(),cost
 if best is None:raise RuntimeError('No feasible bounded least-squares face found')
 return best,faces

class BoundedInnerAllocator(InnerAwareAllocator):
 """Fixed desired cable directions, exact native-force intervals, bounded LS.

 This preserves the native directional feedback. Tracking wrench is soft;
 capability, positive force and the original virtual slew bound remain hard.
 """
 def solve(self,A,w,bias,limits,reference,directions,dt=.01):
  import time
  tic=time.perf_counter()
  if self.force_model is None:raise ValueError('Native inner force context required')
  A,w,limits,ref,q=[np.asarray(v,float) for v in [A,w,limits,reference,directions]];count=len(limits);length=np.linalg.norm(ref,axis=1)
  if A.shape!=(6,3*count) or w.shape!=(6,) or ref.shape!=(count,3) or q.shape!=ref.shape or np.any(length<1e-8) or np.any(limits<=0) or dt<=0 or not np.isfinite(np.r_[A.ravel(),w,limits,ref.ravel(),q.ravel()]).all() or np.any(np.linalg.norm(q,axis=1)<1e-8):raise ValueError('Invalid bounded allocation inputs')
  self.last_failure=None;n=ref/length[:,None];q=q/np.linalg.norm(q,axis=1)[:,None];model=self.force_model;a=np.einsum('nij,nj->ni',model.P,n);offset=np.einsum('nij,nj->ni',model.D,n)+model.b;cap=self.ratio*limits;lower=np.zeros(count);upper=np.full(count,np.inf)
  def fail(i,reason):
   self.last_failure={'类型':'方向保持分配不可行','机号':i+1,'原因':reason,'下界_牛':float(lower[i]) if np.isfinite(lower[i]) else None,'上界_牛':float(upper[i]) if np.isfinite(upper[i]) else None,'模型':model.to_dict(),'输入':{'A':A.tolist(),'w':w.tolist(),'reference':ref.tolist(),'directions':q.tolist(),'limits':limits.tolist(),'previous':None if self.previous is None else self.previous.tolist(),'dt':dt,'rate':self.rate,'ratio':self.ratio}}
   raise RuntimeError(reason+'；不放宽预算或速率约束')
  for i in range(count):
   cosine=float(q[i]@n[i])
   if cosine<np.cos(np.radians(self.cone))-1e-10:fail(i,'保留的期望方向超出绳向锥')
   lower[i]=max(0.,self.minimum/cosine)
   aa=float(a[i]@a[i]);bb=float(a[i]@offset[i]);cc=float(offset[i]@offset[i])-cap[i]**2
   if aa<1e-15:
    if cc>1e-6:fail(i,'内环请求力预算无解')
   else:
    disc=bb*bb-aa*cc
    if disc<-1e-7:fail(i,'内环请求力预算无解')
    radius=np.sqrt(max(0.,disc))/aa;center=-bb/aa;lower[i]=max(lower[i],center-radius);upper[i]=min(upper[i],center+radius)
   scalar=float(a[i]@model.axes[i]);bias_scalar=float(offset[i]@model.axes[i])
   if abs(scalar)<1e-12:
    if bias_scalar<0:fail(i,'最终推力不能保持非负')
   elif scalar>0:lower[i]=max(lower[i],-bias_scalar/scalar)
   else:upper[i]=min(upper[i],-bias_scalar/scalar)
   if self.previous is not None:
    center=float(n[i]@self.previous[i]);lateral=max(0.,float(self.previous[i]@self.previous[i])-center**2);room=(self.rate*dt)**2-lateral
    if room<-1e-7:fail(i,'期望方向变化与硬速率约束无交集')
    radius=np.sqrt(max(0.,room));lower[i]=max(lower[i],center-radius);upper[i]=min(upper[i],center+radius)
   if upper[i]<lower[i]-1e-7:fail(i,'内环预算与正拉力或硬速率区间无交集')
   if upper[i]<lower[i]:upper[i]=lower[i]
  B=np.zeros((3*count,count))
  for i in range(count):B[3*i:3*i+3,i]=n[i]
  scale=float(np.mean(limits));ell=max(float(np.linalg.norm(A[3:])/np.sqrt(2*count)),.1);S=np.diag([1.]*3+[1/ell]*3);C=np.vstack([S@A@B/scale,.01*np.eye(count)/scale]);target=np.r_[S@w/scale,.01*length/scale]
  if np.all(length>=lower) and np.all(length<=upper) and np.linalg.norm(A@ref.ravel()-w)<1e-7:values=length.copy();code=0;iterations=0
  else:
   values=np.clip(length,lower,upper);free=upper-lower>1e-8;fixed=~free
   if np.any(free):
    values[free],iterations=small_box_least_squares(C[:,free],target-C[:,fixed]@values[fixed],lower[free],upper[free])
   else:iterations=0
   code=2
  mu=values[:,None]*n;pred=model.vectors(mu);projection=np.sum(q*mu,axis=1);violations=[np.linalg.norm(pred,axis=1)-cap,self.minimum-projection,np.cos(np.radians(self.cone))*np.linalg.norm(mu,axis=1)-projection,-model.projected(mu)]
  if self.previous is not None:violations.append(np.linalg.norm(mu-self.previous,axis=1)-self.rate*dt)
  violation=max(0.,float(np.max(np.concatenate(violations))))
  if violation>1e-5:fail(int(np.argmax(np.linalg.norm(pred,axis=1)-cap)),'最终约束复核未通过')
  self.previous=mu.copy();achieved=A@mu.ravel()
  return dict(mu=mu,requested=w,achieved=achieved,residual=achieved-w,code=code,iterations=iterations,violation=violation,seconds=time.perf_counter()-tic,nominal_ratio=float(np.max(np.linalg.norm(pred,axis=1)/limits)),l1_budget_ratio=float('nan'),inner_model_enabled=True,direction_preserving=True)
