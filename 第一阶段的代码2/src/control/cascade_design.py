"""Conservative nominal cascade bandwidth design, not a stability proof.

For small angles J theta_ddot + D theta_dot + K theta=0, use
K=diag(J)*wn^2, D=2*zeta*diag(J)*wn. Rope loop frequency sqrt(Kxi).
The ratio 1/4 and critical damping are explicit engineering design choices.
"""
import numpy as np

def attitude_gains(inertia,rope_gain,ratio=.25,zeta=1.):
    I=np.asarray(inertia,float)
    if I.shape!=(3,3) or not np.isfinite(I).all() or np.linalg.eigvalsh(I).min()<=0 or not np.isfinite([rope_gain,ratio,zeta]).all() or rope_gain<=0 or not 0<ratio<.5 or zeta<=0:raise ValueError('invalid inertia or bandwidth design')
    wn=ratio*np.sqrt(rope_gain)
    return np.diag(I)*wn**2,2*zeta*np.diag(I)*wn,float(wn)
