"""Phase-one adapters: real integrated dynamics and original geometric control.
No state assignment after initialization. SI, world +Z up, scalar-first quaternion.
"""
from pathlib import Path
from types import SimpleNamespace
import sys,numpy as np,yaml
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'rotor_tm_sim/src/rotor_tm_sim'),str(ROOT/'rotor_tm_control/src/rotor_tm_control'),str(ROOT/'rotor_tm_utils/src')]
from flexible_cables import FlexibleTransport,CableParameters,rotations
from controller import controller
from stage1_support import add_point_ballast
from ground_takeoff import smooth_reference
from rotor_tm_utils.coupled_mechanics import endpoint_body,cable_direction_state

def rigid_rhs(s,mass,I,force,moment,gravity=9.81):
 d=np.zeros(13);R=rotations(s[None,6:10])[0];omega=s[10:13];q=s[6:10]
 d[:3]=s[3:6];d[3:6]=force*R[:,2]/mass-[0,0,gravity]
 d[6]=-.5*q[1:]@omega;d[7:10]=.5*(q[0]*omega+np.cross(q[1:],omega))
 d[10:13]=np.linalg.solve(I,np.asarray(moment)-np.cross(omega,I@omega));return d
class RigidQuad:
 def __init__(self,mass,inertia):
  self.mass=float(mass);self.I=np.array(inertia,copy=True);self.state=np.zeros(13);self.state[2]=1;self.state[6]=1
 def step(self,dt,force,moment,substep):
  n=int(np.ceil(dt/substep));h=dt/n;s=self.state.copy()
  for _ in range(n):
   f=lambda x:rigid_rhs(x,self.mass,self.I,force,moment)
   a=f(s);b=f(s+h*a/2);c=f(s+h*b/2);d=f(s+h*c);s+=h*(a+2*b+2*c+d)/6;s[6:10]/=np.linalg.norm(s[6:10])
  self.state=s;return s
class IdealWrenchActuator:
 """Zero-lag total-wrench actuator. No per-rotor allocation or torque limits."""
 def __init__(self,max_thrust):self.max=np.asarray(max_thrust,dtype=float)
 def apply(self,force,moment):
  f=np.asarray(force,dtype=float);m=np.asarray(moment,dtype=float)
  if not np.isfinite(f).all() or not np.isfinite(m).all():raise ValueError('Nonfinite control output')
  return np.clip(f,0,self.max),m.copy()
def static_vertical_equilibrium(mass,rho,gravity):
 rho=np.asarray(rho);A=np.vstack([np.ones(len(rho)),rho[:,1],-rho[:,0]])
 rhs=np.array([mass*gravity,0,0]);T=np.linalg.lstsq(A,rhs,rcond=None)[0]
 if np.linalg.norm(A@T-rhs)>1e-9 or np.min(T)<=0:raise ValueError('No positive vertical equilibrium')
 return T

def configurations(kind='symmetric',substep=.001,overrides=None):
 c=ROOT/'rotor_tm_config/config'
 def read(p):return yaml.safe_load((c/p).read_text(encoding='utf-8'))
 def inertia(d):return np.array([[d['I'+a+b] for b in 'xyz'] for a in 'xyz'])
 base=read('load_params/triangular_payload.yaml');mech=read('attach_mechanism/cable/3_robots_triangular_payload_1m.yaml');rope=read('rope_params/hybrid_cables.yaml');u=read('uav_params/snapdragonfly.yaml')
 pg=read('control_params/triangular_payload_cooperative_cable_gains.yaml');ug=read('control_params/snapdragonfly_control_gains.yaml')
 def gain(d,k):return np.diag([d[k][x] for x in 'xyz'])
 rho=np.array([[a[x] for x in 'xyz'] for a in mech['rho']]);mass=base['mass'];I=inertia(base['inertia']);n=3;L=np.array(mech['cable_length']);cg=np.zeros(3)
 settings=overrides or {};mass_scale=float(settings.get('mass_scale',1));size_scale=float(settings.get('anchor_scale',1));length_scale=float(settings.get('length_scale',1))
 if min(mass_scale,size_scale,length_scale)<=0:raise ValueError('Positive configuration scales required')
 mass*=mass_scale;I*=mass_scale*size_scale**2;rho*=size_scale;L*=length_scale
 if kind=='eccentric':mass,cg,I,rho,_=add_point_ballast(mass,I,rho,.0556,[.15,0,0])
 if kind=='single':mass=read('load_params/pointmass_payload.yaml')['mass'];I=np.eye(3)*1e-4;rho=np.zeros((1,3));n=1;L=np.ones(1)
 density=rope['material']['linear_density_kg_per_m'];EA=rope['material']['axial_rigidity_N']
 physical=SimpleNamespace(mass=mass,I=I.copy(),rho_vec_list=rho.T.copy(),cable_length=L.copy(),grav=9.81)
 uav=SimpleNamespace(mass=u['mass'],I=inertia(u['inertia']),arm_length=u['arm_length'],maxF=u['num_props']*u['motor_coefficients']*u['max_rpm']**2,Kp=gain(ug,'pos'),Kd=gain(ug,'vel'),Kpe=gain(ug,'rot'),Kde=gain(ug,'ang'),Kxi=gain(ug,'xi'),Kw=gain(ug,'omg'),l=1.)
 from copy import deepcopy
 us=[deepcopy(uav) for _ in range(n)]
 params=CableParameters(segments=1,linear_density=density,axial_rigidity=EA,axial_viscosity=rope['material']['axial_viscosity_N_s'],drag_per_length=rope['material']['linear_drag_N_s_per_m2'],max_substep=substep)
 model=FlexibleTransport(physical,us,params)
 # Independent nominal construction from the declared matched ideal configuration.
 nominal=deepcopy(physical);share=density*L/2
 nominal.mass,shift,nominal.I,rho=endpoint_body(nominal.mass,nominal.I,rho,share);nominal.rho_vec_list=rho.T.copy()
 nominal.Kp=gain(pg,'pos');nominal.Kd=gain(pg,'vel');nominal.Kpe=gain(pg,'rot') if n>1 else np.zeros((3,3));nominal.Kde=gain(pg,'ang') if n>1 else np.zeros((3,3));nominal.nquad=n;nominal.sim_start=False
 def skew(v):return np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]])
 P=np.vstack([np.tile(np.eye(3),(1,n)),np.hstack([skew(v) for v in rho])]);nominal.pseudo_inv_P=np.linalg.pinv(P)
 controls=deepcopy(us)
 for i,x in enumerate(controls):x.mass+=share[i];x.l=L[i]
 T=static_vertical_equilibrium(nominal.mass,rho,9.81)
 b=model.state[:model.body_size].reshape(n+1,13);b[:]=0;b[:,6]=1;b[0,2]=1;b[1:,:3]=b[0,:3]+rho;b[1:,2]+=L*(1+T/EA)
 meta={'kind':kind,'configuration_overrides':settings,'rope_equivalent_center_shift_m':shift.tolist(),'model':'existing FlexibleTransport massive unilateral elastic link','controller':'existing cooperative_suspended_payload_controller and SO(3) attitude controller','parameter_condition':'matched nominal, ideal timestamped state','load_mass_without_rope_kg':mass,'load_inertia_without_rope_kg_m2':I.tolist(),'body_masses_kg':model.body_masses.tolist(),'rho_m':rho.tolist(),'center_shift_from_original_m':cg.tolist(),'rope':rope,'static_tension_N':T.tolist(),'substep_s':substep,'control_dt_s':.01,'max_thrust_N':[x.maxF for x in us],'simple_load_inertia_assumption':'single case uses isotropic 1e-4 kg m2; zero center attachment torque, attitude is unactuated' if n==1 else None,'initialization':'once at independently calculated static equilibrium; never state-reset during stepping'}
 return model,nominal,controls,meta

def coupled_commands(model,nominal,uavs,controllers,reference):
 b,_,R,points,v,_=model.geometry();p,vel,acc=reference
 col=lambda a:np.asarray(a).reshape(3,1)
 ql={'pos':col(b[0,:3]),'vel':col(b[0,3:6]),'rot':R[0],'omega':col(b[0,10:13]),'pos_des':col(p),'vel_des':col(vel),'acc_des':col(acc),'quat_des':np.array([[1.],[0],[0],[0]]),'omega_des':np.zeros((3,1))}
 qd={}
 for i in range(model.n):
  delta=points[i,0]-points[i,-1];xi,dxi=cable_direction_state(delta,v[i,0]-v[i,-1])
  qd[i]={'xi':col(xi),'xixiT':np.outer(xi,xi),'xidot':col(dxi),'rot':R[i+1],'omega':col(b[i+1,10:13])}
 F=[];M=[];Rd=[];mu=[]
 for i,c in enumerate(controllers):
  z=c.cooperative_suspended_payload_controller(ql,qd,nominal,uavs,i);F.append(float(np.asarray(z[2][i]).item()));M.append(z[3][i].ravel());Rd.append(z[5][i]);mu.append(z[0][3*i:3*i+3].ravel())
 return np.array(F),np.array(M),np.array(Rd),np.array(mu)

def free_position_commands(state,uav,position,velocity=None,acceleration=None,attitude=None):
 R=rotations(state[None,6:10])[0];velocity=np.zeros(3) if velocity is None else velocity;acceleration=np.zeros(3) if acceleration is None else acceleration
 force=uav.mass*(acceleration+uav.Kp@(position-state[:3])+uav.Kd@(velocity-state[3:6])+[0,0,9.81])
 z=force/np.linalg.norm(force);x=np.cross([0,1,0],z);x/=np.linalg.norm(x);Rd=np.column_stack([x,np.cross(z,x),z]) if attitude is None else attitude
 thrust=force@R[:,2] if attitude is None else force[2]/max(R[2,2],.1)
 qd={'rot':R,'rot_des':Rd,'omega':state[10:13,None],'omega_des':np.zeros((3,1))}
 M=controller().quadrotor_attitude_controller(qd,uav).ravel()
 return float(thrust),M,Rd

def line_reference(t):
 origin=np.array([0.,0.,1.]);end=origin+[.2,0,0]
 if t<2:return origin,np.zeros(3),np.zeros(3)
 if t<6:return smooth_reference(t-2,4,origin,end)
 if t<10:return end,np.zeros(3),np.zeros(3)
 if t<14:return smooth_reference(t-10,4,end,origin)
 return origin,np.zeros(3),np.zeros(3)
