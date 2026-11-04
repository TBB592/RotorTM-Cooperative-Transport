"""Deterministic shared airborne verification references; SI units."""
import numpy as np
from ground_takeoff import smooth_reference
DURATION=82.
def mission_reference(t,initial):
    z=np.array([0.,0.,1.]);zero=np.zeros(3)
    if t<10:return 'align',*smooth_reference(t,10,np.asarray(initial),z)
    if t<20:return 'hover',z,zero,zero
    if t<28:return 'line',*smooth_reference(t-20,8,z,np.array([1.,0.,1.]))
    if t<34:return 'line_hold',np.array([1.,0.,1.]),zero,zero
    if t<42:return 'return',*smooth_reference(t-34,8,np.array([1.,0.,1.]),z)
    if t<48:return 'return_hold',z,zero,zero
    if t<74:
        theta,omega,alpha=smooth_reference(t-48,26,np.array(0.),np.array(2*np.pi))
        c=np.cos(theta);s=np.sin(theta)
        return 'circle',np.array([c-1,s,1.]),np.array([-s*omega,c*omega,0.]),np.array([-c*omega**2-s*alpha,-s*omega**2+c*alpha,0.])
    return 'final_hold',z,zero,zero
