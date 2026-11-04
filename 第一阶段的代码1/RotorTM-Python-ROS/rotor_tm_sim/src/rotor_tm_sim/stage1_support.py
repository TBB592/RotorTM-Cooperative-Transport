"""Pure physical configuration and simulated sensor helpers. No prescribed motion."""
from collections import deque
import numpy as np

def add_point_ballast(mass,inertia,anchors,ballast_mass,position):
    M=float(mass);mb=float(ballast_mass);I=np.asarray(inertia,dtype=float);a=np.asarray(anchors,dtype=float);p=np.asarray(position,dtype=float)
    if not np.isfinite([M,mb]).all() or M<=0 or mb<0 or I.shape!=(3,3) or a.ndim!=2 or a.shape[1]!=3 or p.shape!=(3,) or not all(np.isfinite(x).all() for x in [I,a,p]):raise ValueError('Invalid rigid payload inputs')
    if not np.allclose(I,I.T) or np.linalg.eigvalsh(I).min()<=0:raise ValueError('Positive definite inertia required')
    c=mb*p/(M+mb)
    def shift(x):return np.dot(x,x)*np.eye(3)-np.outer(x,x)
    return M+mb,c,I+M*shift(c)+mb*shift(p-c),a-c,-c

def smooth_handover(old,new,elapsed,duration):
    u=1. if duration<=0 else float(np.clip(elapsed/duration,0,1))
    s=u*u*u*(10-15*u+6*u*u)
    return (1-s)*np.asarray(old)+s*np.asarray(new)

class MeasurementChannel:
    """Sample noise once per physics output, then delay entire coherent sample.
    Quaternion is scalar-first. This is a sensor-error experiment, not an EKF.
    """
    def __init__(self,seed=1,delay_s=0.,position_std=0.,velocity_std=0.,attitude_std=0.,omega_std=0.,force_std=0.):
        self.values=[delay_s,position_std,velocity_std,attitude_std,omega_std,force_std]
        if not np.isfinite(self.values).all() or min(self.values)<0:raise ValueError('Nonnegative finite sensor settings required')
        self.delay_s=float(delay_s);self.std=self.values[1:];self.rng=np.random.default_rng(seed);self.samples=deque()
    def sample(self,stamp,bodies,forces):
        b=np.array(bodies,copy=True);f=np.array(forces,copy=True)
        for sl,std in [(slice(0,3),self.std[0]),(slice(3,6),self.std[1]),(slice(10,13),self.std[3])]:
            if std:b[:,sl]+=self.rng.normal(0,std,b[:,sl].shape)
        if self.std[2]:
            v=self.rng.normal(0,self.std[2],(len(b),3));angle=np.linalg.norm(v,axis=1,keepdims=True)
            dq=np.concatenate([np.cos(angle/2),v*np.sinc(angle/(2*np.pi))/2],axis=1)
            q=b[:,6:10].copy();b[:,6:7]=dq[:,:1]*q[:,:1]-np.sum(dq[:,1:]*q[:,1:],axis=1,keepdims=True)
            b[:,7:10]=dq[:,:1]*q[:,1:]+q[:,:1]*dq[:,1:]+np.cross(dq[:,1:],q[:,1:])
            b[:,6:10]/=np.linalg.norm(b[:,6:10],axis=1,keepdims=True)
        if self.std[4]:f+=self.rng.normal(0,self.std[4],f.shape)
        self.samples.append((float(stamp),b,f))
        cutoff=float(stamp)-self.delay_s
        while len(self.samples)>1 and self.samples[1][0]<=cutoff+1e-6:self.samples.popleft()
        t,x,y=self.samples[0];return t,x.copy(),y.copy()
