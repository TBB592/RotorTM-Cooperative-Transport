"""Bounded tension-error candidate; does not add a second full cable force."""
import numpy as np
class TensionFeedback:
 def __init__(self,n,gain=.1,limit=10.,rate=100.,timeout=.05):
  self.gain=gain;self.limit=limit;self.rate=rate;self.timeout=timeout;self.delta=np.zeros(n);self.last=None;self.rows=[]
 def correct(self,mu,directions,packet,clock,dt=.01):
  mu=np.asarray(mu,float);q=np.asarray(directions,float).reshape(mu.shape)
  target=np.sum(q*mu,axis=1);valid=np.zeros(len(mu),bool);measured=np.full(len(mu),np.nan)
  if packet is not None and packet.frame=='world_force_on_payload' and packet.forces.shape==mu.shape:
   age=clock-packet.timestamp
   if np.isfinite(age) and -1e-9<=age<=self.timeout:
    measured=np.sum(q*packet.forces,axis=1);valid=packet.valid&np.isfinite(measured)&(target>.5)
  desired=np.clip(self.gain*(target-measured),-self.limit,self.limit)
  desired=np.where(valid,desired,0.)
  self.delta=np.where(valid,self.delta+np.clip(desired-self.delta,-self.rate*dt,self.rate*dt),0.)
  self.delta=np.maximum(self.delta,-.9*np.maximum(target,0))
  scale=np.ones(len(mu));scale[valid]+=self.delta[valid]/target[valid]
  self.last=dict(target=target.copy(),measured=measured.copy(),delta=self.delta.copy(),valid=valid.copy())
  self.rows.append([clock,*target,*measured,*self.delta,*valid.astype(int)])
  return mu*scale[:,None]
 def save(self,path):
  import csv
  n=len(self.delta)
  with open(path,'w',encoding='utf-8-sig',newline='') as f:
   w=csv.writer(f);w.writerow(['物理时间_秒']+[f'吊点{i+1}{kind}' for kind in ['目标投影拉力_牛','测量投影拉力_牛','拉力修正_牛','反馈有效_布尔'] for i in range(n)]);w.writerows(self.rows)
