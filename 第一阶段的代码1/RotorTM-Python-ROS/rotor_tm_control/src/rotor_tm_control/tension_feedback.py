"""Bounded synthetic/real sensor tension feedback, independent of ROS/model truth."""
import numpy as np
class TensionFeedback:
    def __init__(self,gain=.3,limit=.25,tau=.05,timeout=.25):
        if min(gain,limit,tau,timeout)<=0:raise ValueError('positive gains and times required')
        self.gain=gain;self.limit=limit;self.tau=tau;self.timeout=timeout
        self.sample=None
        self.diagnostics=(0.,0.,0.,0.)
    @property
    def filtered(self):return None if self.sample is None else self.sample[0]
    def update(self,force,stamp,received,frame='simulator'):
        f=np.asarray(force,dtype=float)
        if f.shape!=(3,) or not np.isfinite(np.r_[f,stamp,received]).all() or frame!='simulator':return False
        old=self.sample
        if old is not None and stamp<=old[1]:return False
        measured=float(np.linalg.norm(f))
        if old is not None:
            dt=stamp-old[1];alpha=dt/(self.tau+dt);measured=old[0]+alpha*(measured-old[0])
        self.sample=(measured,float(stamp),float(received))
        return True
    def correction(self,xi,desired,now,enabled=True):
        direction=np.asarray(xi,dtype=float).reshape(3);target=np.asarray(desired,dtype=float).reshape(3)
        if not np.isfinite(np.r_[direction,target,now]).all():return np.zeros(3)
        norm=np.linalg.norm(direction)
        if norm<1e-8:return np.zeros(3)
        direction=direction/norm;required=max(0.,float(-direction@target));sample=self.sample
        valid=enabled and sample is not None and 0<=now-sample[2]<=self.timeout
        correction=float(np.clip(self.gain*(required-sample[0]),-self.limit,self.limit)) if valid else 0.
        self.diagnostics=(required,sample[0] if sample is not None else 0.,correction,float(valid))
        return -direction*correction
