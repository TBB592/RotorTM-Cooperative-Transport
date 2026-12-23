"""Causal diagnostic for the progress controller. Never commands actuators."""
from collections import deque
import numpy as np

class DirectionWarning:
    """First-order angular-error trend, using only past paired sensor samples."""
    def __init__(self,window=.2,actuator=.05,dt=.01):
        if not all(np.isfinite([window,actuator,dt])) or min(window,dt)<=0. or actuator<0.:
            raise ValueError('invalid timing')
        self.dt=dt
        self.window=window
        self.actuator=actuator
        self.n=round(window/dt)
        if self.n<1 or abs(self.n*dt-window)>1.e-7:raise ValueError('non-integral window')
        self.past=deque(maxlen=self.n+1)

    def step(self,clock,stamp,q,goal,valid):
        """goal is the allocated target at the source timestamp, not at reception."""
        if (not valid or not np.isfinite([clock,stamp]).all() or stamp>clock+1.e-8 or
            clock-stamp>.15+1.e-8 or not np.isfinite(q).all() or not np.isfinite(goal).all()):
            self.past.clear()
            return None
        norm=np.linalg.norm
        a,b=norm(q,axis=1),norm(goal,axis=1)
        if q.shape!=(3,3) or goal.shape!=(3,3) or min(a)<1.e-8 or min(b)<=.5:
            self.past.clear()
            return None
        if self.past and abs(stamp-self.past[-1][0]-self.dt)>1.e-7:
            self.past.clear()
        angle=np.degrees(np.arccos(np.clip(np.sum(q*goal,axis=1)/(a*b),-1.,1.)))
        self.past.append((stamp,angle))
        if len(self.past)<=self.n:return None
        # Short-horizon screening only. Do not turn past derivatives into wind preview.
        growth=np.maximum(0.,(angle-self.past[0][1])/self.window)
        return angle,angle+(clock-stamp+self.actuator+self.window)*growth
