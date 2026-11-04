"""Shared mass-reference and cable-kinematics conventions for plant and controller."""
import numpy as np
def endpoint_body(base_mass,base_inertia,anchors,point_masses):
 rho=np.asarray(anchors,dtype=float);mi=np.asarray(point_masses,dtype=float);I=np.asarray(base_inertia,dtype=float)
 if base_mass<=0 or rho.shape!=(len(mi),3) or np.any(mi<0) or not all(np.isfinite(x).all() for x in [rho,mi,I]):raise ValueError('Invalid endpoint equivalent body')
 mass=float(base_mass+mi.sum());center=np.sum(mi[:,None]*rho,axis=0)/mass
 def parallel(p):return p@p*np.eye(3)-np.outer(p,p)
 inertia=I.copy()
 for p,m in zip(rho,mi):inertia+=m*parallel(p)
 inertia-=mass*parallel(center)
 return mass,center,inertia,rho-center

def cable_direction_state(relative_position,relative_velocity):
 p=np.asarray(relative_position,dtype=float).reshape(3);v=np.asarray(relative_velocity,dtype=float).reshape(3);length=np.linalg.norm(p)
 if not np.isfinite(p).all() or not np.isfinite(v).all() or length<1e-8:raise ValueError('Cable direction unavailable')
 q=p/length;return q,(v-q*(q@v))/length
