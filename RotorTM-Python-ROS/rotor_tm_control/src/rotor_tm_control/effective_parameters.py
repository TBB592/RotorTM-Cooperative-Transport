"""Match the controller to the endpoint-equivalent rope mass used by the simulator."""
import numpy as np
def match_rope_endpoint_parameters(payload,uavs,linear_density):
    if not np.isfinite(linear_density) or linear_density<0:raise ValueError('density must be finite and nonnegative')
    if getattr(payload,'_rope_mass_compensated',False):return
    shares=linear_density*np.asarray(payload.cable_length,dtype=float)/2
    rho=np.asarray(payload.rho_vec_list,dtype=float).T
    inertia=np.array(payload.I,dtype=float,copy=True)
    for point,mass in zip(rho,shares):inertia+=mass*(np.dot(point,point)*np.eye(3)-np.outer(point,point))
    payload.mass+=float(shares.sum());payload.I=inertia;payload.invI=np.linalg.inv(inertia)
    for uav,mass in zip(uavs,shares):uav.mass+=float(mass)
    payload._rope_mass_compensated=True