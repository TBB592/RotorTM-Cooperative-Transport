"""Apply experiment initial conditions once; never prescribe airborne motion."""
import numpy as np


def apply_airborne_initial(model,config):
    if not config:return
    bodies=model.state[:model.body_size].reshape(model.n+1,13)
    for key,shape,sl in [('body_quaternions_wxyz',(model.n+1,4),slice(6,10)),
                         ('body_velocities_m_s',(model.n+1,3),slice(3,6)),
                         ('body_angular_velocities_rad_s',(model.n+1,3),slice(10,13))]:
        value=np.asarray(config[key],dtype=float)
        if value.shape!=shape or not np.isfinite(value).all():raise ValueError('Invalid initial '+key)
        bodies[:,sl]=value
    if not np.allclose(np.linalg.norm(bodies[:,6:10],axis=1),1,atol=1e-6):raise ValueError('Initial quaternions must be unit length')
    offsets=np.asarray(config['uav_position_offsets_m'],dtype=float)
    if offsets.shape!=(model.n,3) or not np.isfinite(offsets).all():raise ValueError('Invalid initial UAV offsets')
    bodies[1:,:3]+=offsets
