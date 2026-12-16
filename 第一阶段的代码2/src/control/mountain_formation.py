"""Independent MuJoCo comparison. Position tracking with static load sharing."""
import numpy as np
from scipy.spatial.transform import Rotation


def geometry(p):
    xy=p.rho_vec_list[:2].T
    theta=np.deg2rad(p.vehicle_geometry['名义绳索张开角_度'])
    radial=xy/np.linalg.norm(xy,axis=1)[:,None]
    unit=np.column_stack((radial*np.sin(theta),np.full(3,np.cos(theta))))
    if not np.allclose(unit[:,:2].sum(axis=0),0,atol=1e-7):
        raise ValueError("静载均分要求对称张开")
    return p.rho_vec_list.T+p.cable_length[:,None]*unit, unit*p.mass*p.grav/(3*np.cos(theta))


def formation_control(observed,p,craft,hover,bias,ref,age):
    # Only timestamped UAV feedback, no payload truth or measured cable force.
    position,velocity,acceleration,_=ref
    x=observed[1:]
    error=position+hover-(x[:,:3]+age*x[:,3:6])
    dv=velocity-x[:,3:6]
    rotations=Rotation.from_quat(x[:,[7,8,9,6]]).as_matrix()
    forces=[];moments=[]
    for i,a in enumerate(craft):
        R=rotations[i]
        desired=(a.mass+p.mass/3)*acceleration+bias[i]+a.mass*(
            np.array([0.,0.,a.grav])+a.Kp@error[i]+a.Kd@dv[i])
        forces.append(desired@R[:,2])
        z=desired/np.linalg.norm(desired)
        # Thrust-axis alignment with heading error for yaw.
        axis=np.cross(np.array([0.,0.,1.]),R.T@z)
        axis[2]=-np.arctan2(R[1,0],R[0,0])
        omega=x[i,10:13]
        moments.append(a.Kpe@axis-a.Kde@omega+np.cross(omega,a.I@omega))
    return np.array(forces),np.array(moments)
