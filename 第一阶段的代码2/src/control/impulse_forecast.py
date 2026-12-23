"""Causal shadow predictor for archived E17 controller observations. No air inputs."""
from collections import deque
import numpy as np


class ImpulseForecast:
    """Predict changes relative to the fast impulse using delayed supervision.

    The label at tick k estimates the disturbance at k-9 (40 ms link
    plus the 50 ms group delay of a ten-interval momentum window).
    Both horizontal axes share scalar coefficients to avoid assuming a wind axis.
    """

    def __init__(self, lead=10):
        if not isinstance(lead,int) or lead<0:
            raise ValueError("lead in nonnegative control ticks")
        self.previous=np.zeros((2,2))
        self.fast=np.zeros((3,2))
        self.buffer=deque(maxlen=10)
        self.features=deque(maxlen=lead+9)
        self.gram=np.eye(4)*40.
        self.rhs=np.zeros(4)
        self.weights=np.zeros(4)
        self.tick=0

    def step(self,slow):
        # Exactly invert the two causal observer poles, never a centered difference.
        first=(slow-.973*self.previous[0])/.027
        impulse=(first-.973*self.previous[1])/.027
        self.previous[:]=slow,first
        self.buffer.append(impulse)
        for i,alpha in enumerate((.115,.115,.035)):
            self.fast[i]+=alpha*((self.fast[i-1] if i else impulse)-self.fast[i])
        f,g,h=self.fast
        label=np.mean(self.buffer,axis=0)
        x=np.stack((f-g,g-h,g-slow,label-g),axis=1)/40.
        if len(self.features)==self.features.maxlen and len(self.buffer)==10:
            past,base=self.features[0]
            y=(label-base)/40.
            self.gram=.998*self.gram+past.T@past+.002*np.eye(4)
            self.rhs=.998*self.rhs+past.T@y
            if self.tick%5==0:
                self.weights=np.linalg.solve(self.gram,self.rhs)
        self.features.append((x,g.copy()))
        self.tick+=1
        delta=40.*(x@self.weights)
        pred=g+delta*min(1.,65./max(1.e-8,np.linalg.norm(delta)))
        return tuple(v*min(1.,305./max(1.e-8,np.linalg.norm(v))) for v in
                     (g,g+.24*(g-h),pred))
