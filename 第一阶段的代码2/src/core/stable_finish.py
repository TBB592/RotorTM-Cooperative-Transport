"""Evaluation-only stable-arrival monitor; does not overwrite physical state."""
import numpy as np
class StableFinish:
 def __init__(self,window=3.,position=.1,attitude=5.,speed=.05,max_gap=.015):
  self.window=window;self.position=position;self.attitude=attitude;self.speed=speed;self.max_gap=max_gap;self.since=None;self.last=None
 def update(self,t,position,attitude,speed):
  values=np.asarray([t,position,attitude,speed],float)
  good=np.isfinite(values).all() and position<=self.position and attitude<=self.attitude and speed<=self.speed
  gap=self.last is not None and not 0<t-self.last<=self.max_gap+1e-9
  if not good:self.since=None
  elif self.since is None or gap:self.since=t
  self.last=t
  return bool(good and self.since is not None and t-self.since>=self.window-1e-9)
