"""Match the controller to the endpoint-equivalent rope mass used by the simulator."""
import numpy as np
from rotor_tm_utils.coupled_mechanics import endpoint_body
def match_rope_endpoint_parameters(payload,uavs,linear_density):
    if not np.isfinite(linear_density) or linear_density<0:raise ValueError('density must be finite and nonnegative')
    if getattr(payload,'_rope_mass_compensated',False):return
    shares=linear_density*np.asarray(payload.cable_length,dtype=float)/2
    rho=np.asarray(payload.rho_vec_list,dtype=float).T
    payload.mass,shift,inertia,rho=endpoint_body(payload.mass,payload.I,rho,shares)
    payload.I=inertia;payload.invI=np.linalg.inv(inertia);payload.rho_vec_list=rho.T
    payload.rope_reference_shift=shift
    def skew(v):return np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]])
    payload.rho_vec_asym_mat=np.hstack([skew(p) for p in rho])
    payload.P=np.vstack([np.tile(np.eye(3),(1,len(rho))),payload.rho_vec_asym_mat]);payload.pseudo_inv_P=np.linalg.pinv(payload.P)
    for uav,mass in zip(uavs,shares):uav.mass+=float(mass)
    payload._rope_mass_compensated=True