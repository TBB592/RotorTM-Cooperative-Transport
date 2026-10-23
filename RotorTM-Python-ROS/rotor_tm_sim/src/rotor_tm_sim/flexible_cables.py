"""Massive tensile cable elements coupled to rigid payload and quadrotors.

Example parameters are not measurements of any commercial rope. No bending,
contact, breakage or knot model is included. SI units throughout.
"""
from dataclasses import dataclass
import numpy as np

@dataclass(frozen=True)
class CableParameters:
    segments: int = 6
    linear_density: float = .006
    axial_rigidity: float = 200.
    axial_viscosity: float = .15
    drag_per_length: float = .02
    max_substep: float = .0005
    def __post_init__(self):
        if self.segments<1 or int(self.segments)!=self.segments:
            raise ValueError('segments must be an integer >= 1')
        if min(self.linear_density,self.axial_rigidity,self.max_substep)<=0:
            raise ValueError('density, rigidity and substep must be positive')
        if min(self.axial_viscosity,self.drag_per_length)<0:
            raise ValueError('damping must be nonnegative')

def segment_forces(points,velocities,rest_lengths,axial_rigidity,viscosity):
    delta=np.diff(points,axis=1)
    length=np.linalg.norm(delta,axis=-1)
    direction=delta/np.maximum(length[:,:,None],1e-12)
    speed=np.sum(np.diff(velocities,axis=1)*direction,axis=-1)
    extension=length-rest_lengths
    tension=np.where(extension>=0,np.maximum(0,(axial_rigidity*extension+viscosity*speed)/rest_lengths),0.)
    traction=tension[:,:,None]*direction
    forces=np.zeros_like(points)
    forces[:,:-1]+=traction
    forces[:,1:]-=traction
    return forces,tension

def rotations(quaternions):
    q=quaternions/np.maximum(np.linalg.norm(quaternions,axis=1,keepdims=True),1e-12)
    w,x,y,z=q.T
    return np.stack([1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),
                     2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),
                     2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)],axis=1).reshape(-1,3,3)

class FlexibleTransport:
    def __init__(self,payload,uavs,parameters=None,initial_position=(0,0,1)):
        self.parameters=parameters or CableParameters()
        self.n=len(uavs);self.segments=self.parameters.segments
        self.max_thrust=np.array([getattr(u,"maxF",np.inf) for u in uavs],dtype=float)
        self.ground_heights=None
        self.body_size=13*(self.n+1)
        self.lengths=np.asarray(payload.cable_length,dtype=float)
        if self.lengths.shape!=(self.n,) or np.any(self.lengths<=0):
            raise ValueError('one positive cable length per UAV is required')
        self.rho=np.asarray(payload.rho_vec_list,dtype=float).T
        self.gravity=float(payload.grav)
        segment_mass=self.parameters.linear_density*self.lengths/self.segments
        endpoint_mass=segment_mass/2
        self.node_masses=np.broadcast_to(segment_mass[:,None],(self.n,self.segments-1)).copy()
        self.body_masses=np.array([payload.mass+endpoint_mass.sum()]+[u.mass+endpoint_mass[i] for i,u in enumerate(uavs)])
        payload_inertia=np.array(payload.I,dtype=float,copy=True)
        for r,m in zip(self.rho,endpoint_mass):
            payload_inertia+=m*(np.dot(r,r)*np.eye(3)-np.outer(r,r))
        self.inertias=np.stack([payload_inertia]+[u.I for u in uavs])
        self.inv_inertias=np.linalg.inv(self.inertias)
        self.rest_lengths=np.broadcast_to((self.lengths/self.segments)[:,None],(self.n,self.segments)).copy()
        self.total_mass=float(self.body_masses.sum()+self.node_masses.sum())
        bodies=np.zeros((self.n+1,13));bodies[:,6]=1
        bodies[0,:3]=initial_position
        anchors=bodies[0,:3]+self.rho
        bottom_load=self.body_masses[0]*self.gravity/self.n
        static_tensions=bottom_load+segment_mass[:,None]*self.gravity*np.arange(self.segments)[None,:]
        element_lengths=self.rest_lengths*(1+static_tensions/self.parameters.axial_rigidity)
        heights=np.cumsum(element_lengths,axis=1)
        nodes=np.zeros((self.n,self.segments-1,6))
        nodes[:,:,:3]=anchors[:,None,:]
        nodes[:,:,2]+=heights[:,:-1]
        bodies[1:,:3]=anchors
        bodies[1:,2]+=heights[:,-1]
        self.state=np.concatenate([bodies.ravel(),nodes.ravel()])

    def geometry(self,state=None):
        s=self.state if state is None else state
        bodies=s[:self.body_size].reshape(self.n+1,13)
        nodes=s[self.body_size:].reshape(self.n,self.segments-1,6)
        r=rotations(bodies[:,6:10])
        rotated=self.rho@r[0].T
        anchors=bodies[0,:3]+rotated
        anchor_vel=bodies[0,3:6]+np.cross(np.broadcast_to(bodies[0,10:13],self.rho.shape),self.rho)@r[0].T
        points=np.concatenate([anchors[:,None,:],nodes[:,:,:3],bodies[1:,:3,None].transpose(0,2,1)],axis=1)
        velocities=np.concatenate([anchor_vel[:,None,:],nodes[:,:,3:6],bodies[1:,3:6,None].transpose(0,2,1)],axis=1)
        return bodies,nodes,r,points,velocities,rotated

    def derivative(self,state,thrusts,moments,external_force=None,external_torque=None):
        b,n,r,p,v,rotated=self.geometry(state)
        forces,tensions=segment_forces(p,v,self.rest_lengths,self.parameters.axial_rigidity,self.parameters.axial_viscosity)
        world_force=np.zeros((self.n+1,3))
        world_force[0]=forces[:,0].sum(axis=0)
        if external_force is not None: world_force[0]+=external_force
        world_force[1:]=r[1:,:,2]*np.asarray(thrusts)[:,None]+forces[:,-1]
        torque=np.zeros_like(world_force)
        torque[0]=r[0].T@np.cross(rotated,forces[:,0]).sum(axis=0)
        if external_torque is not None: torque[0]+=external_torque
        torque[1:]=moments
        db=np.zeros_like(b);db[:,:3]=b[:,3:6]
        db[:,3:6]=world_force/self.body_masses[:,None]
        db[:,5]-=self.gravity
        omega=b[:,10:13];q=b[:,6:10]
        db[:,6]=-.5*np.sum(q[:,1:]*omega,axis=1)
        db[:,7:10]=.5*(q[:,:1]*omega+np.cross(q[:,1:],omega))
        angular_momentum=np.einsum('bij,bj->bi',self.inertias,omega)
        db[:,10:13]=np.einsum('bij,bj->bi',self.inv_inertias,torque-np.cross(omega,angular_momentum))
        if self.ground_heights is not None:
            resting=(b[:,2]<=self.ground_heights+1e-9)&(b[:,5]<=0)&(db[:,5]<0)
            db[resting,2]=0.;db[resting,5]=0.
            # Flat, non-tipping landing gear approximation while supported.
            db[resting,6:13]=0.
        dn=np.zeros_like(n);dn[:,:,:3]=n[:,:,3:6]
        drag=self.parameters.drag_per_length*(self.lengths/self.segments)[:,None,None]*n[:,:,3:6]
        dn[:,:,3:6]=(forces[:,1:-1]-drag)/self.node_masses[:,:,None]
        dn[:,:,5]-=self.gravity
        return np.concatenate([db.ravel(),dn.ravel()])

    def step(self,dt,thrusts,moments,external_force=None,external_torque=None):
        if dt<=0: raise ValueError('dt must be positive')
        effective_mass=(self.node_masses.min(axis=1) if self.segments>1 else
                        1/(1/self.body_masses[1:]+self.n/self.body_masses[0]))
        stiffness=self.parameters.axial_rigidity/(self.lengths/self.segments)
        damping=self.parameters.axial_viscosity/(self.lengths/self.segments)
        h_limit=min(self.parameters.max_substep,.5*float(np.min(np.sqrt(effective_mass/stiffness))),
                    .5*float(np.min(effective_mass/np.maximum(damping,1e-12))))
        count=int(np.ceil(dt/h_limit));h=dt/count
        s=self.state.copy()
        def f(y): return self.derivative(y,thrusts,moments,external_force,external_torque)
        for _ in range(count):
            a=f(s);b=f(s+.5*h*a);c=f(s+.5*h*b);d=f(s+h*c)
            s+=h*(a+2*b+2*c+d)/6
            bodies=s[:self.body_size].reshape(self.n+1,13)
            if self.ground_heights is not None:
                contact=bodies[:,2]<self.ground_heights
                bodies[contact,2]=self.ground_heights[contact]
                bodies[contact,5]=np.maximum(bodies[contact,5],0.)
                bodies[contact,6:10]=[1.,0,0,0];bodies[contact,10:13]=0.
            bodies[:,6:10]/=np.linalg.norm(bodies[:,6:10],axis=1,keepdims=True)
        if not np.isfinite(s).all(): raise FloatingPointError('non-finite flexible cable state')
        self.state=s
        return s

    def diagnostics(self):
        b,n,r,p,v,rotated=self.geometry()
        forces,t=segment_forces(p,v,self.rest_lengths,self.parameters.axial_rigidity,self.parameters.axial_viscosity)
        strain=(np.linalg.norm(np.diff(p,axis=1),axis=-1)-self.rest_lengths)/self.rest_lengths
        return {'points':p,'segment_tensions':t,'bottom_tension':t[:,0],'top_tension':t[:,-1],
                'max_strain':np.maximum(strain,0).max(axis=1),'slack_segments':np.sum(t<1e-5,axis=1),
                'elastic_energy':float(np.sum(.5*self.parameters.axial_rigidity*self.rest_lengths*np.maximum(strain,0)**2))}

