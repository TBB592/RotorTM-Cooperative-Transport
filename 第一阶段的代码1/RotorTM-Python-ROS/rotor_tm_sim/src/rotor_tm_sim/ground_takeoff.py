"""Simplified flat landing-gear support and a separate measured-force takeoff mode."""
import numpy as np
from flexible_cables import rotations

def smooth_reference(t,duration,start,end):
    u=float(np.clip(t/duration,0,1));d=np.asarray(end)-np.asarray(start)
    s=10*u**3-15*u**4+6*u**5
    v=(30*u**2-60*u**3+30*u**4)/duration
    a=(60*u-180*u**2+120*u**3)/duration**2
    if t<0 or t>duration:v=a=0.
    return np.asarray(start)+s*d,v*d,a*d

def initialize_ground(model,config=None):
    if model.segments!=1:raise ValueError('ground mode supports single-element ropes only')
    b=model.state[:model.body_size].reshape(model.n+1,13)
    config=config or {}
    horizontal=b[0,:2].copy()
    payload_height=float(config.get('ground_payload_height_m',.04))
    uav_height=float(config.get('ground_uav_height_m',.08))
    spread=float(config.get('ground_spread_m',.65))
    b[:]=0.;b[:,6]=1.;b[0,:2]=horizontal;b[0,2]=payload_height
    radial=model.rho.copy();radial[:,2]=0
    norm=np.linalg.norm(radial,axis=1,keepdims=True)
    if np.any(norm<1e-6):raise ValueError('nonzero radial anchor separation required')
    radial/=norm
    b[1:,:3]=b[0,:3]+model.rho+spread*radial;b[1:,2]=uav_height
    model.ground_heights=np.r_[payload_height,np.full(model.n,uav_height)]
    return b.copy()

from dataclasses import dataclass,asdict

@dataclass(frozen=True)
class TakeoffParameters:
    free_speed:float=.5
    capture_speed:float=.04
    lift_speed:float=.45
    formation_speed:float=.35
    free_acceleration:float=.5
    capture_acceleration:float=.15
    lift_acceleration:float=.35
    formation_acceleration:float=.35
    capture_margin:float=.02
    min_reference_duration:float=.5
    readiness_position:float=.04
    readiness_speed:float=.05
    readiness_tilt_deg:float=3.
    readiness_uav_speed:float=.1
    handover_dwell:float=.6
    lift_headroom_fraction:float=.5
    def __post_init__(self):
        if any(not np.isfinite(v) or v<=0 for v in asdict(self).values()):
            raise ValueError('takeoff limits must be finite and positive')
        if self.lift_headroom_fraction>1:
            raise ValueError('lift headroom fraction must not exceed one')

class TakeoffController:
    """Generate references and forces; never prescribe the plant's airborne state.

    Uses ideal pose/force measurements in this first-stage model. Material values
    are not calibrated to a real rope. Nominal parameters are frozen at creation.
    """
    def __init__(self,model,target_height=1.,parameters=None,nominal=None):
        self.model=model;self.parameters=parameters or TakeoffParameters()
        p=nominal if nominal is not None else model
        self.parameter_source="declared_nominal_configuration" if nominal is not None else "legacy_known_parameter_baseline"
        if len(p.body_masses)!=model.n+1:raise ValueError("Nominal and physical team topology must agree")
        self.nominal_masses=p.body_masses.copy();self.nominal_inertias=p.inertias.copy()
        self.gravity=float(p.gravity);self.lengths=p.lengths.copy()
        self.rigidity=float(nominal.axial_rigidity if nominal is not None else model.parameters.axial_rigidity)
        self.max_thrust=np.array(p.max_thrust,copy=True)
        if not np.isfinite(self.max_thrust).all() or np.any(self.max_thrust<=0):
            raise ValueError('known positive actuator limits are required')
        bodies=model.geometry()[0];self.initial_payload=bodies[0,:3].copy()
        self.target_height=float(target_height);self.payload_goal=self.initial_payload.copy();self.payload_goal[2]=self.target_height
        self.start=bodies[1:,:3].copy();self.rho=p.rho.copy()
        self.radial=self.start-(self.initial_payload+self.rho);self.radial[:,2]=0.
        horizontal=np.linalg.norm(self.radial,axis=1)
        if np.any(horizontal>=self.lengths-self.parameters.capture_margin):
            raise ValueError('initial spread leaves no slack capture margin')
        if self.target_height<=self.initial_payload[2]:raise ValueError('target must be above ground')
        A=np.vstack([np.ones(model.n),self.rho[:,1],-self.rho[:,0]])
        self.vertical_load=np.linalg.lstsq(A,np.array([self.nominal_masses[0]*self.gravity,0.,0.]),rcond=None)[0]
        if np.any(self.vertical_load<=0):raise ValueError('vertical equilibrium is infeasible at these anchors')
        self.free=self.start.copy()
        self.free[:,2]=self.initial_payload[2]+self.rho[:,2]+np.sqrt((self.lengths-self.parameters.capture_margin)**2-horizontal**2)
        # Align while the load is still supported. A slanted load-lifting stage
        # can exceed thrust even when final vertical hover is feasible.
        self.slack_aligned=self.initial_payload+self.rho
        self.slack_aligned[:,2]+=self.lengths-self.parameters.capture_margin
        self.capture=self.initial_payload+self.rho
        self.capture[:,2]+=self._span(np.zeros(model.n))
        self.vertical=self.capture.copy();self.vertical[:,2]+=self.target_height-self.initial_payload[2]
        self.spread=self.vertical.copy()  # historical diagnostics alias
        static_demand=self.nominal_masses[1:]*self.gravity+self.vertical_load
        self.vertical_acceleration_capacity=self.gravity*(self.max_thrust/static_demand-1.)
        if np.any(self.vertical_acceleration_capacity<=0):
            raise ValueError('nominal vertical hover exceeds thrust capacity; takeoff refused')
        self.lift_acceleration_limit=min(self.parameters.lift_acceleration,
            self.parameters.lift_headroom_fraction*float(self.vertical_acceleration_capacity.min()))
        p=self.parameters
        # Bounds for the nonlinear slack arc: |s'| <= 15/8 and
        # |s''| <= 10 sqrt(3)/3 on the unit-duration quintic.
        h2=horizontal**2;zmin=np.sqrt((self.lengths-p.capture_margin)**2-h2)
        path_speed=np.sqrt(h2+(h2/zmin)**2)
        path_curvature=h2/zmin+h2**2/zmin**3
        vmax=float(path_speed.max())*1.875
        amax=float(path_curvature.max())*1.875**2+float(path_speed.max())*10*np.sqrt(3)/3
        alignment=max(vmax/p.formation_speed,np.sqrt(amax/p.formation_acceleration),p.min_reference_duration)
        self.durations=np.array([
            self._duration(self.free-self.start,p.free_speed,p.free_acceleration),alignment,
            self._duration(self.capture-self.slack_aligned,p.capture_speed,p.capture_acceleration),
            self._duration(self.vertical-self.capture,p.lift_speed,self.lift_acceleration_limit),p.min_reference_duration])
        self.boundaries=np.cumsum(self.durations)
        self.total_duration=float(self.boundaries[-1])
        self.phase_names=('free_ascent','slack_alignment','soft_tension','load_lifting','formation_settling')
        self.last_thrust_demand=np.zeros(model.n)
    def _duration(self,delta,speed,accel):
        distance=float(np.linalg.norm(delta,axis=1).max())
        return max(1.875*distance/speed,np.sqrt((10*np.sqrt(3)/3)*distance/accel),self.parameters.min_reference_duration)
    def _span(self,horizontal):
        # Static vertical force balance for an elastic link, not a plant state.
        h=np.asarray(horizontal);v=np.sqrt(np.maximum(self.lengths**2-h**2,1e-8))
        for _ in range(8):
            d=np.sqrt(h*h+v*v)
            residual=self.rigidity/self.lengths*(d-self.lengths)*v/d-self.vertical_load
            derivative=self.rigidity/self.lengths*(1-self.lengths*h*h/d**3)
            v-=residual/np.maximum(derivative,1e-8)
        return v
    def _formation_position(self,s):
        radial=(1-float(s))*self.radial
        p=self.payload_goal+self.rho+radial
        p[:,2]=self.payload_goal[2]+self.rho[:,2]+self._span(np.linalg.norm(radial,axis=1))
        return p
    def _formation_derivatives(self,s):
        h=1e-4;p=self._formation_position(s);left=self._formation_position(s-h);right=self._formation_position(s+h)
        return p,(right-left)/(2*h),(right-2*p+left)/h**2
    def _slack_alignment_derivatives(self,s):
        u=1.-float(s);h2=np.sum(self.radial**2,axis=1)
        z=np.sqrt((self.lengths-self.parameters.capture_margin)**2-u*u*h2)
        pos=self.initial_payload+self.rho+u*self.radial;pos[:,2]=self.initial_payload[2]+self.rho[:,2]+z
        first=-self.radial.copy();first[:,2]=u*h2/z
        second=np.zeros_like(first);second[:,2]=-h2/z-u*u*h2*h2/z**3
        return pos,first,second
    def phase_name(self,t):
        return self.phase_names[min(int(np.searchsorted(self.boundaries,t,side='right')),len(self.phase_names)-1)]
    def reference(self,t):
        k=int(np.searchsorted(self.boundaries,t,side='right'))
        if k>=4:return self.vertical.copy(),np.zeros_like(self.vertical),np.zeros_like(self.vertical)
        origin=0. if k==0 else self.boundaries[k-1]
        if k==1:
            s,ds,dds=smooth_reference(t-origin,self.durations[k],np.array(0.),np.array(1.))
            p,Ps,Pss=self._slack_alignment_derivatives(float(s))
            return p,Ps*ds,Pss*ds**2+Ps*dds
        starts={0:self.start,2:self.slack_aligned,3:self.capture}
        ends={0:self.free,2:self.capture,3:self.vertical}
        return smooth_reference(t-origin,self.durations[k],starts[k],ends[k])
    def commands(self,t):
        m=self.model;b,n,r,points,v,_=m.geometry()
        target,velocity,accel=self.reference(t)
        info=m.diagnostics();xi=points[:,0]-points[:,-1];xi/=np.linalg.norm(xi,axis=1,keepdims=True)
        measured_rope_force=info['top_tension'][:,None]*xi
        desired=self.nominal_masses[1:,None]*(accel+6*(target-b[1:,:3])+4*(velocity-b[1:,3:6])+np.array([0,0,self.gravity]))-measured_rope_force
        thrusts=np.zeros(m.n);moments=np.zeros((m.n,3))
        for i in range(m.n):
            z=desired[i]/max(np.linalg.norm(desired[i]),1e-9)
            x=np.cross([0,1,0],z);x/=max(np.linalg.norm(x),1e-9);y=np.cross(z,x)
            rd=np.column_stack([x,y,z]);rot=r[i+1]
            e=.5*(rd.T@rot-rot.T@rd);angle=np.array([e[2,1],e[0,2],e[1,0]])
            omega=b[i+1,10:13];inertia=self.nominal_inertias[i+1]
            moments[i]=np.cross(omega,inertia@omega)-np.array([.25,.25,.08])*angle-np.array([.025,.025,.005])*omega
            self.last_thrust_demand[i]=desired[i]@rot[:,2]
            thrusts[i]=np.clip(self.last_thrust_demand[i],0,self.max_thrust[i])
        return thrusts,moments
    def ready(self,t):
        b=self.model.geometry()[0];q=b[0,6:10];p=self.parameters
        tilt=np.arccos(np.clip(1-2*(q[1]**2+q[2]**2),-1,1))
        return bool(t>=self.total_duration and np.linalg.norm(b[0,:3]-self.payload_goal)<p.readiness_position
                    and np.linalg.norm(b[0,3:6])<p.readiness_speed and tilt<np.radians(p.readiness_tilt_deg)
                    and np.max(np.linalg.norm(b[1:,3:6],axis=1))<p.readiness_uav_speed
                    and np.min(self.model.diagnostics()['top_tension'])>.05
                    and np.all(self.last_thrust_demand<=self.max_thrust))
