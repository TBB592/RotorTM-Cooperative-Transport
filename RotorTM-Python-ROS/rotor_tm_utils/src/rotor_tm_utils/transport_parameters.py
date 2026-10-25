"""Independent controller parameter snapshot, loaded only from declared inputs."""
from dataclasses import dataclass
from pathlib import Path
import hashlib
import numpy as np
import yaml
from rotor_tm_utils.coupled_mechanics import endpoint_body

@dataclass(frozen=True)
class TransportParameters:
    body_masses: np.ndarray
    inertias: np.ndarray
    rho: np.ndarray
    lengths: np.ndarray
    max_thrust: np.ndarray
    gravity: float
    axial_rigidity: float
    sources: dict
    reference_shift: object = None
    def snapshot(self):
        return {'body_masses_kg':self.body_masses.tolist(),'inertias_kg_m2':self.inertias.tolist(),
                'anchors_from_payload_reference_m':self.rho.tolist(),'lengths_m':self.lengths.tolist(),
                'max_thrust_N':self.max_thrust.tolist(),'gravity_m_s2':self.gravity,
                'axial_rigidity_N':self.axial_rigidity,'sources':self.sources,'reference_shift_from_base_payload_m':None if self.reference_shift is None else self.reference_shift.tolist(),'reference_frame':'declared payload plus compensated endpoint masses center of mass'}

def load_transport_parameters(payload_path,mechanism_path,uav_directory,rope_path,compensate_rope=True):
    sources={}
    def read(path):
        path=Path(path);raw=path.read_bytes();sources[str(path)]={'sha256':hashlib.sha256(raw).hexdigest()}
        data=yaml.safe_load(raw)
        if not isinstance(data,dict):raise ValueError('Parameter file must be a mapping')
        return data
    def inertia(d):
        a=np.array([[d['I'+i+j] for j in 'xyz'] for i in 'xyz'],dtype=float)
        if not np.isfinite(a).all() or not np.allclose(a,a.T,atol=1e-12) or np.linalg.eigvalsh(a).min()<=0:
            raise ValueError('Inertia must be finite, symmetric and positive definite')
        return a
    p=read(payload_path);m=read(mechanism_path);rope=read(rope_path)
    lengths=np.asarray(m['cable_length'],dtype=float);n=len(m['robot_list'])
    rho=np.array([[v[k] for k in 'xyz'] for v in m['rho']],dtype=float)
    if n<1 or m['num_of_robots']!=n or lengths.shape!=(n,) or rho.shape!=(n,3):raise ValueError('Inconsistent team topology')
    masses=[float(p['mass'])];inertias=[inertia(p['inertia'])];maxF=[]
    for name in m['robot_list']:
        u=read(Path(uav_directory)/(name+'.yaml'));masses.append(float(u['mass']));inertias.append(inertia(u['inertia']))
        maxF.append(float(u['num_props'])*float(u['motor_coefficients'])*float(u['max_rpm'])**2)
    density=float(rope['material']['linear_density_kg_per_m']);EA=float(rope['material']['axial_rigidity_N'])
    if not np.isfinite([density,EA]).all() or density<0 or EA<=0:raise ValueError('Invalid rope material inputs')
    masses=np.array(masses);inertias=np.array(inertias);maxF=np.array(maxF)
    if not all(np.isfinite(a).all() for a in [masses,inertias,lengths,rho,maxF]) or np.min(masses)<=0 or np.min(lengths)<=0 or np.min(maxF)<=0:raise ValueError('Invalid physical inputs')
    shift=np.zeros(3)
    if compensate_rope:
        if rope['numerics']['segments']!=1:raise ValueError('Endpoint nominal compensation requires one-link rope')
        shares=density*lengths/2
        masses[0],shift,inertias[0],rho=endpoint_body(masses[0],inertias[0],rho,shares)
        masses[1:]+=shares
    for array in [masses,inertias,lengths,rho,maxF]:array.setflags(write=False)
    return TransportParameters(masses,inertias,rho,lengths,maxF,9.81,EA,sources,reference_shift=shift)
