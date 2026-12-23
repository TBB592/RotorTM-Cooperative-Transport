"""Short dropout hypothesis. Causal two-channel bias consensus, offline candidate."""
from collections import deque
import numpy as np


class BiasConsensus:
    def __init__(self,mass,velocity_std,dt=.01,impulse_samples=41):
        self.dt=dt
        self.n=impulse_samples
        times=(np.arange(impulse_samples)-(impulse_samples-1)*.5)*dt
        self.std=mass*velocity_std/np.linalg.norm(times)
        # Compare consecutive impulse spans. Do not count overlapping frames
        # as independent samples when applying the dead band.
        self.history=deque(maxlen=2*(impulse_samples-1)+1)
        self.key=None

    def update(self,stamp,channel,aircraft,angular,angular_weight,original,accepted):
        k=round(stamp/self.dt)
        if (self.key!=(k-1,channel) or not accepted or angular_weight<=.5):
            self.history.clear()
        self.key=(k,channel)
        if not accepted or not np.isfinite([aircraft,angular,angular_weight,original]).all():
            self.history.clear()
            return np.nan,0.
        if angular_weight<=.5:
            return original,0.
        self.history.append(angular-aircraft)
        # Independent of payload truth, actuator feedback and fault schedule.
        if len(self.history)<self.n:
            return original,0.
        bias=float(np.median(self.history))
        # Sparse persistent bias. Attenuate rather than amplifying small offsets.
        gain=max(0.,1.-(2*self.std/max(abs(bias),1e-9))**2)
        return aircraft+angular_weight*(angular-aircraft-gain*bias),gain*bias
