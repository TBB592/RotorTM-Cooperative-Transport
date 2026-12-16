"""World-wrench nullspace internal-force allocation; native inner control unchanged."""
import numpy as np
from constrained_allocation import wrench_matrix

def spread_forces(R,rho,base,masses,limits,angle,gravity):
 base=np.asarray(base,float).reshape(-1,3);n=len(masses);A=wrench_matrix(R,rho)
 if not 0<=angle<70:raise ValueError('名义张开角须在0至70度之间')
 radial=rho[:2].T.copy();radial/=np.linalg.norm(radial,axis=1)[:,None]
 desired=np.column_stack([radial*np.maximum(base[:,2:3],0)*np.tan(np.radians(angle)),np.zeros(n)])
 desired=(R@desired.T).T.ravel();delta=((np.eye(3*n)-np.linalg.pinv(A)@A)@desired).reshape(n,3)
 bias=np.column_stack([np.zeros((n,2)),np.asarray(masses)*gravity])
 def valid(s):
  f=base+s*delta
  return np.all(f[:,2]>0) and np.all(np.linalg.norm(f+bias,axis=1)<=np.asarray(limits)+1e-8)
 if not valid(0):raise ValueError('所需虚拟载荷合力已超过名义推力运行预算')
 lo,hi=0.,1.
 if valid(hi):lo=hi
 else:
  for _ in range(40):
   mid=(lo+hi)/2
   if valid(mid):lo=mid
   else:hi=mid
 return base+lo*delta,lo

def hover_configuration(rho,lengths,payload_mass,masses,angle,gravity):
 vertical=np.vstack([np.ones(len(masses)),rho[1],-rho[0]]);share=np.linalg.lstsq(vertical,[payload_mass*gravity,0,0],rcond=None)[0]
 if np.any(share<=0):raise ValueError('初始吊点无法正拉力平衡')
 base=np.column_stack([np.zeros((len(masses),2)),share]);mu,_=spread_forces(np.eye(3),rho,base,masses,[np.inf]*len(masses),angle,gravity)
 direction=mu/np.linalg.norm(mu,axis=1)[:,None]
 return rho.T+np.asarray(lengths)[:,None]*direction,mu+np.column_stack([np.zeros((len(masses),2)),np.asarray(masses)*gravity])

def commands(pl,qd,p,u,controllers,force_feedback=None,force_packet=None,clock=0.,allocator=None,structure=None,impulse=None,preview=None,t=0.):
 # Upstream computes requested payload wrench and attachment acceleration.
 mu,attach,_,_,_,_=controllers[0].cooperative_suspended_payload_controller(pl,qd,p,u,0)
 angle=p.vehicle_geometry.get('名义绳索张开角_度',0.)
 adjusted,scale=spread_forces(pl['rot'],p.rho_vec_list,mu,[a.mass for a in u],[np.inf if allocator is not None else a.maxF for a in u],angle,p.grav)
 if allocator is not None:
  if hasattr(allocator,'set_context'):allocator.set_context(qd,attach,u)
  bias=np.array([u[i].mass*attach[:,i] for i in range(len(u))])
  result=allocator.solve(wrench_matrix(pl['rot'],p.rho_vec_list),wrench_matrix(pl['rot'],p.rho_vec_list)@mu.ravel(),bias,[a.maxF for a in u],adjusted,[-qd[i]['xi'].ravel() for i in range(len(u))])
  allocator.last=result;adjusted=result['mu']
 if structure is not None and preview is not None:
  t=float(np.clip(t,0,preview.duration))
  adjusted=preview.mu(t)
 if force_feedback is not None:
  adjusted=force_feedback.correct(adjusted,[-qd[i]['xi'].ravel() for i in range(len(u))],force_packet,clock)
 if structure is not None:
  from native_inner_force import NativeInnerForceModel
  native=NativeInnerForceModel.from_feedback(qd,attach,u).vectors(adjusted)
  positions,static=hover_configuration(p.rho_vec_list,p.cable_length,p.mass,[a.mass for a in u],angle,p.grav)
  if preview is not None:
   positions=preview.offsets(t)
   shared=preview.shared_acceleration(pl)
   static=adjusted.copy()
   static[:,2]+=np.array([a.mass*a.grav for a in u])
  mixed=[]
  for i,a in enumerate(u):
   position_error=pl["pos_des"].ravel()+positions[i]-qd[i]["pos"].ravel()
   velocity_error=pl["vel_des"].ravel()-qd[i]["vel"].ravel()
   tracking=static[i]+(a.mass+p.mass/len(u))*pl["acc_des"].ravel()+a.mass*(a.Kp@position_error+a.Kd@velocity_error)
   if preview is not None:
    velocity_error+=preview.offsets(t,1)[i]
    tracking=static[i]+a.mass*(shared+pl["acc_des"].ravel()+preview.offsets(t,2)[i]+a.Kp@position_error+a.Kd@velocity_error)
   mixed.append((1.-structure)*native[i]+structure*tracking)
  if hasattr(preview,'refine'):
   mixed,adjusted=preview.refine(mixed,qd,structure)
  if impulse is not None:mixed=impulse.correct(np.asarray(mixed),static)
 forces=[];moments=[];rotations=[]
 for i,c in enumerate(controllers):
  qd[i].update(yaw_des=0.,yawdot_des=0.,mu_des=adjusted[i].reshape(3,1),attach_accel=attach[:,i:i+1])
  if hasattr(c,'set_reference_clock'):c.set_reference_clock(clock)
  if structure is None:
   F,M,R=c.cooperative_attitude_controller(qd,i,u[i])
  else:
   # Blend two world-force requests before the original attitude controller.
   # Both see only delayed/estimated feedback. Neither is an applied force.
   q=qd[i];a=u[i]
   force=mixed[i]
   if not np.isfinite(force).all() or force[2]<=0:raise ValueError('编队合力无效')
   z=force/np.linalg.norm(force);x=np.cross([0.,1.,0.],z);x/=np.linalg.norm(x)
   R=np.column_stack([x,np.cross(z,x),z])
   q.update(rot_des=R,omega_des=np.zeros((3,1)))
   F=force@q["rot"][:,2]
   M=c.quadrotor_attitude_controller(q,a)
  forces.append(float(np.asarray(F).item()));moments.append(np.asarray(M).ravel());rotations.append(R)
 if allocator is not None and hasattr(allocator,'verify_outputs'):allocator.verify_outputs(adjusted,forces)
 return np.asarray(forces),np.asarray(moments),rotations,adjusted,scale
