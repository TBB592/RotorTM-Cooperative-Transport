"""Bounded vertical acceleration bias from measured tracking error, not true mass."""
import math
class HeightBiasIntegrator:
    def __init__(self,gain=2.,limit=2.,max_step=.2):
        if not all(math.isfinite(v) and v>0 for v in [gain,limit,max_step]):raise ValueError('Positive finite settings required')
        self.gain=float(gain);self.limit=float(limit);self.max_step=float(max_step);self.reset()
    def reset(self):self.value=0.;self.last_time=None
    def update(self,error,stamp,active,upper_saturated=False,lower_saturated=False):
        if not active:self.reset();return self.value
        if stamp is None or not math.isfinite(float(stamp)) or not math.isfinite(float(error)):return self.value
        stamp=float(stamp)
        if self.last_time is None:self.last_time=stamp;return self.value
        dt=stamp-self.last_time
        if dt<0:self.reset();self.last_time=stamp;return self.value
        if dt==0:return self.value
        self.last_time=stamp
        if dt>self.max_step:return self.value
        delta=self.gain*float(error)*dt
        if (upper_saturated and delta>0) or (lower_saturated and delta<0):return self.value
        self.value=max(-self.limit,min(self.limit,self.value+delta))
        return self.value
