"""Causal filtered reference derivatives; no plant forces, future samples or truth."""
import math
import numpy as np
from scipy.spatial.transform import Rotation


class DirectionJet:
    def __init__(self,tau=.04,max_gap=.2):
        if not math.isfinite(tau) or tau<=0:raise ValueError('positive filter time required')
        self.tau=tau;self.max_gap=max_gap;self.last=None
        self.d=np.zeros(3);self.dd=np.zeros(3)

    def update(self,vector,stamp):
        v=np.asarray(vector,dtype=float).reshape(3);norm=np.linalg.norm(v)
        if not np.isfinite(v).all() or norm<1e-9:raise ValueError('finite nonzero direction required')
        q=v/norm
        if stamp is None or not math.isfinite(float(stamp)):
            self.last=None;self.d[:]=0;self.dd[:]=0
        elif self.last is None or stamp<self.last[0] or stamp-self.last[0]>self.max_gap:
            self.last=(float(stamp),q.copy());self.d[:]=0;self.dd[:]=0
        elif stamp>self.last[0]:
            dt=stamp-self.last[0];a=dt/(self.tau+dt)
            raw=(q-self.last[1])/dt;previous=self.d.copy()
            self.d+=a*(raw-self.d)
            self.dd+=a*((self.d-previous)/dt-self.dd)
            self.last=(float(stamp),q.copy())
        P=np.eye(3)-np.outer(q,q);d=P@self.d
        dd=P@self.dd-q*float(d@d)
        return q,d,dd


class AttitudeJet:
    def __init__(self,tau=.04,max_gap=.2):
        if not math.isfinite(tau) or tau<=0:raise ValueError('positive filter time required')
        self.tau=tau;self.max_gap=max_gap;self.last=None
        self.w=np.zeros(3);self.a=np.zeros(3)

    def update(self,R,stamp):
        R=np.asarray(R,dtype=float).reshape(3,3)
        if not np.isfinite(R).all():raise ValueError('finite rotation required')
        if stamp is None or not math.isfinite(float(stamp)):
            self.last=None;self.w[:]=0;self.a[:]=0
        elif self.last is None or stamp<self.last[0] or stamp-self.last[0]>self.max_gap:
            self.last=(float(stamp),R.copy());self.w[:]=0;self.a[:]=0
        elif stamp>self.last[0]:
            dt=stamp-self.last[0];alpha=dt/(self.tau+dt)
            raw=Rotation.from_matrix(R@self.last[1].T).as_rotvec()/dt
            before=self.w.copy();self.w+=alpha*(raw-self.w)
            self.a+=alpha*((self.w-before)/dt-self.a)
            self.last=(float(stamp),R.copy())
        return R.T@self.w,R.T@self.a
