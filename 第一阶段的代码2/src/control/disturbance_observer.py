"""Bounded velocity-innovation estimate of nominal load generalized force.

This estimates lumped mismatch, not true mass or wind. No plant parameters used.
"""
import numpy as np

class ForceBiasObserver:
    def __init__(self,tau=1.,limit=3.):
        if not np.isfinite([tau,limit]).all() or min(tau,limit)<=0:raise ValueError('invalid observer settings')
        self.tau,self.limit=float(tau),float(limit);self.value=np.zeros(3)
    def update(self,acceleration_innovation,sensitivity,dt):
        e=np.asarray(acceleration_innovation,float);G=np.asarray(sensitivity,float)
        if e.shape!=(3,) or G.shape!=(3,3) or not np.isfinite(np.r_[e,G.ravel(),dt]).all() or dt<=0:raise ValueError('invalid innovation')
        correction=np.linalg.solve(G,e)
        self.value=np.clip(self.value+(1-np.exp(-dt/self.tau))*correction,-self.limit,self.limit)
        return self.value.copy()
