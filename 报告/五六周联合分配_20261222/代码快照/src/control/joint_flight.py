"""Full-run specialization, guard inputs never include plant or weather."""
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import joint_guard
from blind_transport import norm
from cable_damping import tension_map
FILES=[Path(joint_guard.__file__)]

class Flight(joint_guard.Guard):
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.track=self.fused

    def allocate(self,base):
        tr=self.tracker
        f=super().allocate(base)
        if self.obs.status=='有效':
            # Check total increment relative to the unmodified inner output.
            J,_=tension_map(tr.q,tr.body,tr.axes@tr.rot.T,tr.mass,tr.rot@tr.inv@tr.rot.T,tr.m.ravel())
            delta=f-base
            dt=J@delta
            if np.any(self.obs.tension+dt<.5*(self.obs.tension+.5)-1.e-7):
                raise RuntimeError('联合增量预计张力低于保护下界')
            tr.rows[-1][3:12]=[*(self.limits-base),*delta,*dt]
        return f

    def fused(self,team,pl,qd,original):
        # PreloadTeam asks for axial and rate feedback in succession.
        # Compute the shared state and both outputs once per control period.
        tr=team.tracker
        if tr.gain.shape[1]==45:
            return self.rate_output
        n=team.base/norm(team.base,axis=1,keepdims=True)
        x=pl['pos'].ravel()-pl['pos_des'].ravel()
        v=pl['vel'].ravel()-pl['vel_des'].ravel()
        theta=Rotation.from_matrix(pl['rot']).as_rotvec()
        omega=pl['rot']@pl['omega'].ravel()
        nominal=team.base+tr.m*(pl['acc_des'].ravel()+[0,0,tr.g])
        q=-np.stack([qd[i]['xi'].ravel() for i in range(3)])
        dq=-np.stack([qd[i]['xidot'].ravel() for i in range(3)])
        shape=np.einsum('ijk,ik->ij',tr.plane,(q-n)*team.length)
        speed=np.einsum('ijk,ik->ij',tr.plane,dq*team.length)
        body=np.stack([qd[i]['rot'][:,2] for i in range(3)])
        rate=np.stack([qd[i]['rot']@qd[i]['omega'].ravel() for i in range(3)])
        scale=norm(nominal,axis=1,keepdims=True)
        force=(body*scale-nominal)[:,:2]
        derivative=(np.cross(rate,body)*scale)[:,:2]
        state=np.concatenate([a.ravel() for a in (x,theta,shape,v,omega,speed,force,derivative)])
        axial=nominal-(tr.gain@state).reshape(3,3)
        proposed=axial
        if team.activity>0.:
            last=team.last_request if team.last_request is not None else nominal
            change=-(team.rateK@np.concatenate((state,(last-nominal).ravel()))).reshape(3,3)
            proposed=last+.01*change
        blend=tr.cfg.get('混合',1.)
        f=original+blend*(proposed-original)
        if tr.cfg.get('轴向'):
            # Select a separate projected axial component, keeping the attitude reference.
            tr.body=body
            tr.axial=np.sum(axial*body,axis=1)
            tr.roll=team.rho[:,:2]@np.array([theta[1],-theta[0]])
            tr.spin=team.rho[:,:2]@np.array([omega[1],-omega[0]])
            tr.obs=team.obs
            tr.residual=(q[:,:2]@(team.obs.extra-team.steer)[:2])
            tr.residual-=tr.residual.mean()
            tr.limits=team.limits
            tr.q=q
            tr.rot=pl['rot']
            f[:,2]=original[:,2]
        # Project the desired correction into a conservative convex inner envelope.
        # Independent downstream checks still test the final controller commands.
        z=np.clip(f[:,2],.5*team.limits,.992*team.limits)
        budget=np.minimum(z*np.tan(np.deg2rad(28.)),np.sqrt((.994*team.limits)**2-z*z))
        xy=f[:,:2]*np.minimum(1.,budget/np.maximum(1e-8,norm(f[:,:2],axis=1)))[:,None]
        team.rate_output=np.column_stack((xy,z))
        return team.rate_output


def choose(name):
    class Candidate(Flight):version=name
    return Candidate
