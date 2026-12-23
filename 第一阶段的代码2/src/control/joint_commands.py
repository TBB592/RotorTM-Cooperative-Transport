"""Specialization for spread_integral + D. Retain the original SO(3) inner controller."""
import numpy as np
from native_inner_force import NativeInnerForceModel,hat

def commands(pl,qd,p,u,controllers,force_feedback=None,force_packet=None,clock=0.,allocator=None,structure=None,impulse=None,preview=None,t=0.):
    if (len(u)!=3 or preview is None or structure!=.8 or preview.group!='D'
        or any(a is not None for a in (force_feedback,allocator,impulse))):
        raise RuntimeError('快速入口仅用于固定三机 D')
    # The preview overwrites both spread and hover targets unconditionally.
    # Only the attachment acceleration survives from upstream payload control.
    w=hat(pl['omega'])
    ep=pl['pos_des']-pl['pos']
    ev=pl['vel_des']-pl['vel']
    a=pl['acc_des']+p.Kp@ep+p.Kd@ev
    attach=a+np.array([[0.],[0.],[p.grav]])+(pl['rot']@w@w)@p.rho_vec_list
    t=max(0.,min(preview.duration,t))
    mu=preview.mu(t)
    native=NativeInnerForceModel.from_feedback(qd,attach,u).vectors(mu)
    shared=preview.shared_acceleration(pl)
    acc=pl['acc_des'].ravel()
    mixed=[]
    for i,ac in enumerate(u):
        x=pl['pos_des'].ravel()+preview.pos[i]-qd[i]['pos'].ravel()
        v=pl['vel_des'].ravel()-qd[i]['vel'].ravel()+preview.velocity[i]
        static=mu[i].copy()
        static[2]+=ac.mass*ac.grav
        track=static+ac.mass*(shared+acc+ac.Kp@x+ac.Kd@v)
        mixed.append((1.-structure)*native[i]+structure*track)
    f,target=preview.refine(mixed,qd,structure)
    if not np.isfinite(f).all() or f[:,2].min()<=0:raise ValueError('编队合力无效')
    z=f/np.linalg.norm(f,axis=1,keepdims=True)
    x=np.column_stack((z[:,2],np.zeros(3),-z[:,0]))
    x/=np.linalg.norm(x,axis=1,keepdims=True)
    R=np.stack([x,np.cross(z,x),z],axis=2)
    thrust=[];moments=[]
    for i,c in enumerate(controllers):
        q=qd[i]
        q.update(rot_des=R[i],omega_des=np.zeros((3,1)),yaw_des=0.,yawdot_des=0.,mu_des=target[i].reshape(3,1),attach_accel=attach[:,i:i+1])
        thrust.append(f[i]@q['rot'][:,2])
        moments.append(c.quadrotor_attitude_controller(q,u[i]).ravel())
    return np.asarray(thrust),np.asarray(moments),list(R),target,1.
