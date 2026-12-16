"""Nominal suspended-load tangent dynamics. No simulated plant or weather inputs."""
import numpy as np
from scipy.linalg import solve_continuous_are,block_diag
from scipy.spatial.transform import Rotation
from constrained_allocation import skew
norm=np.linalg.norm


def tangent_gain(p,u,static,settings):
    """Linearized inextensible cables, including preload stiffness and attitude lag."""
    mass=block_diag(p.mass*np.eye(3),p.I,np.zeros((6,6)))
    spring=np.zeros((12,12))
    B=np.zeros((12,9))
    plane=[]
    for i,(r,force,aircraft) in enumerate(zip(p.rho_vec_list.T,static,u)):
        n=force/norm(force)
        basis=np.linalg.svd(n[None,:])[2][1:]
        plane.append(basis)
        sl=slice(6+2*i,8+2*i)
        J=np.zeros((3,12))
        J[:,:3]=np.eye(3)
        J[:,3:6]=-skew(r)
        J[:,sl]=basis.T
        mass+=aircraft.mass*(J.T@J)
        B[:,3*i:3*i+3]=J.T
        spring[sl,sl]=np.eye(2)*norm(force)/p.cable_length[i]
        spring[3:6,3:6]+=np.eye(3)*(r@force)-.5*(np.outer(force,r)+np.outer(r,force))
    A=np.zeros((36,36))
    G=np.zeros((36,9))
    A[:12,12:24]=np.eye(12)
    A[12:24,:12]=-np.linalg.solve(mass,spring)
    H=np.linalg.solve(mass,B)
    xy=np.array([0,1,3,4,6,7])
    A[12:24,24:30]=H[:,xy]
    G[12:24,2::3]=H[:,2::3]
    wn=8.
    A[24:30,30:]=np.eye(6)
    A[30:,24:30]=-wn**2*np.eye(6)
    A[30:,30:]=-2*wn*np.eye(6)
    G[30:,xy]=wn**2*np.eye(6)
    pos,angle,cable,effort=settings[:4]
    weights=np.array([pos,pos,pos,angle,angle,angle]+[cable]*6)
    Q=np.diag(np.r_[1/weights**2,1/(weights*4)**2,np.zeros(12)])
    R=np.diag(np.tile([1/100**2,1/100**2,1/effort**2],3))
    if len(settings)>4:
        A=np.block([[A,G],[np.zeros((9,45))]])
        G=np.vstack((np.zeros((36,9)),np.eye(9)))
        Q=block_diag(Q,R)
        R=np.eye(9)/settings[4]**2
    K=np.linalg.solve(R,G.T@solve_continuous_are(A,G,Q,R))
    return np.array(plane),K


class ReserveTracking:
    def __init__(self,p,u,team,cfg):
        self.plane,self.gain=tangent_gain(p,u,team.static,cfg['尺度'])
        self.m=np.array([a.mass for a in u])[:,None]
        self.g=p.grav
        self.cfg=cfg
        self.activation=0.
        self.previous=np.zeros(3)
        self.inertia=np.asarray([a.I for a in u])
        self.limited=0
        self.predicted=np.zeros(3)
        self.before=np.zeros(3)
        self.axes=team.rho
        self.inv=np.linalg.inv(p.I)
        self.mass=p.mass
        self.rows=[]
        self.allocation=[]
        self.headroom=cfg.get('预留比例',0.)
        self.support=cfg.get('支撑权重',0.)
        if not (0.<=self.headroom<1. and 0.<=self.support<np.inf):
            raise ValueError('余量与支撑权重越界')
        if self.headroom and (cfg.get('轴向')!=1. or not cfg.get('余量保护')):
            raise ValueError('余量分配要求完整轴向通道和张力保护')

    def feedback(self,team,pl,qd,original):
        n=team.base/norm(team.base,axis=1,keepdims=True)
        x=pl['pos'].ravel()-pl['pos_des'].ravel()
        v=pl['vel'].ravel()-pl['vel_des'].ravel()
        theta=Rotation.from_matrix(pl['rot']).as_rotvec()
        omega=pl['rot']@pl['omega'].ravel()
        nominal=team.base+self.m*(pl['acc_des'].ravel()+[0,0,self.g])
        q=-np.stack([qd[i]['xi'].ravel() for i in range(3)])
        dq=-np.stack([qd[i]['xidot'].ravel() for i in range(3)])
        shape=np.einsum('ijk,ik->ij',self.plane,(q-n)*team.length)
        speed=np.einsum('ijk,ik->ij',self.plane,dq*team.length)
        body=np.stack([qd[i]['rot'][:,2] for i in range(3)])
        rate=np.stack([qd[i]['rot']@qd[i]['omega'].ravel() for i in range(3)])
        scale=norm(nominal,axis=1,keepdims=True)
        force=(body*scale-nominal)[:,:2]
        derivative=(np.cross(rate,body)*scale)[:,:2]
        state=np.concatenate([a.ravel() for a in (x,theta,shape,v,omega,speed,force,derivative)])
        if self.gain.shape[1]==45:
            last=team.last_request if team.last_request is not None else nominal
            change=-(self.gain@np.r_[state,(last-nominal).ravel()]).reshape(3,3)
            proposed=last+.01*change
        else:
            proposed=nominal-(self.gain@state).reshape(3,3)
        blend=self.cfg.get('混合',1.)
        f=original+blend*(proposed-original)
        if self.cfg.get('轴向'):
            # Select a separate projected axial component, keeping the attitude reference.
            self.body=body
            self.axial=np.sum(proposed*body,axis=1)
            self.roll=team.rho[:,:2]@np.array([theta[1],-theta[0]])
            self.spin=team.rho[:,:2]@np.array([omega[1],-omega[0]])
            self.obs=team.obs
            self.residual=(q[:,:2]@(team.obs.extra-team.steer)[:2])
            self.residual-=self.residual.mean()
            self.limits=team.limits
            self.q=q
            self.rot=pl['rot']
            f[:,2]=original[:,2]
        # Project the desired correction into a conservative convex inner envelope.
        # Independent downstream checks still test the final controller commands.
        z=np.clip(f[:,2],.5*team.limits,.992*team.limits)
        budget=np.minimum(z*np.tan(np.deg2rad(28.)),np.sqrt((.994*team.limits)**2-z*z))
        xy=f[:,:2]*np.minimum(1.,budget/np.maximum(1e-8,norm(f[:,:2],axis=1)))[:,None]
        return np.column_stack((xy,z))

    def apply(self,base):
        reserve=self.limits*.99-base
        # Do not redirect vertical thrust into slow attitude reference motion.
        delta=(self.axial-base)
        vertical=self.body[:,2]
        delta-=vertical*(vertical@delta)/(vertical@vertical)
        if self.obs.status!='有效':
            delta*=0.
        if self.obs.status=='有效':
            kp,kd=self.cfg.get('姿态',[0.,0.])
            delta+=kp*self.roll+kd*self.spin-self.cfg.get('残差',0.)*self.residual
        delta=np.clip(delta,-np.minimum(120.,np.maximum(base,0.)),np.maximum(0.,reserve))
        if self.cfg.get('余量保护'):
            from cable_damping import tension_map
            o=self.obs
            fresh=o.status=='有效'
            self.activation=max(self.activation*.995,min(1.,max(0.,(norm(o.extra)-4.)/8.))) if fresh else 0.
            J,_=tension_map(self.q,self.body,self.axes@self.rot.T,self.mass,self.rot@self.inv@self.rot.T,self.m.ravel())
            dt=J@delta
            slack=float(np.min((o.tension-.5)*.5/np.maximum(-dt,1.e-8))) if fresh else 0.
            scale=max(0.,min(self.activation,slack))
            delta*=scale
            if not fresh:
                delta=self.previous-np.clip(self.previous,-2.4,2.4)
                delta=np.clip(delta,-np.maximum(base,0.),np.maximum(0.,reserve))
            if self.headroom:
                requested=base+delta
                ceiling=self.limits*(1.-self.headroom)
                force=reserve_project(requested,vertical,ceiling,self.support if fresh else 0.)
                delta=force-base
                predicted=o.tension+J@delta
                if fresh and np.any(predicted<.5*(o.tension+.5)-1.e-7):
                    raise RuntimeError('预留动力后预计张力超出保护范围')
                self.allocation.append([self.time,*requested,*force,*(force-requested),vertical@(force-requested)])
            self.previous=delta.copy()
            self.rows.append([self.time,self.activation,scale,*(self.limits-base),*delta,*(J@delta),*(self.limits-base-delta),*self.before,*self.predicted])
        return base+self.cfg['轴向']*delta

    def attitude_budget(self,f,previous,qd,limits):
        """Predict native SO(3) request and backtrack in the feasible force segment."""
        R=np.array([qd[i]['rot'] for i in range(3)])
        omega=np.stack([qd[i]['omega'].ravel() for i in range(3)])
        Iomega=np.einsum('ijk,ik->ij',self.inertia,omega)
        inertial=np.cross(omega,Iomega)-16.*Iomega

        def ratios(candidate):
            z=candidate/norm(candidate,axis=1,keepdims=True)
            x=np.column_stack((z[:,2],np.zeros(3),-z[:,0]))
            x/=norm(x,axis=1,keepdims=True)
            desired=np.stack([x,np.cross(z,x),z],axis=2)
            angle=desired.transpose(0,2,1)@R
            diff=angle-angle.transpose(0,2,1)
            e=.5*diff[:,[2,0,1],[1,2,0]]
            moment=inertial-64.*np.einsum('ijk,ik->ij',self.inertia,e)
            return np.max(abs(moment)/limits,axis=1)
        high=ratios(f)
        self.before=self.predicted=high
        threshold=self.cfg['力矩预算比例']
        mask=high>threshold
        if not mask.any():
            return f
        low=ratios(previous)
        move=f-previous
        out=f.copy()
        for i in np.where(mask)[0]:
            self.limited+=1
            if low[i]>=threshold:
                if low[i]<high[i]:
                    out[i]=previous[i]
                continue
            a,b=0.,1.
            for _ in range(8):
                mid=(a+b)*.5
                if ratios(previous+mid*move)[i]<=threshold:
                    a=mid
                else:
                    b=mid
            out[i]=previous[i]+a*move[i]
        self.predicted=ratios(out)
        return out


def reserve_project(request,z,cap,weight):
    """Minimize ||f-r||² + weight*(z.T@(f-r))² on the nominal reserve box.
    For nonnegative requests and upward axes only upper bounds can bind.
    """
    if min(z)<=0 or min(request)<0:
        raise RuntimeError('余量分配输入不满足正推力条件')
    bound=request>cap
    if not bound.any():
        return request
    for _ in range(len(z)):
        free=~bound
        missing=z[bound]@(request[bound]-cap[bound])
        step=weight*missing/(1.+weight*(z[free]@z[free]))
        f=np.where(bound,cap,request+step*z)
        more=(f>cap)&free
        if not more.any():
            return f
        bound|=more
    raise RuntimeError('推力余量分配未收敛')
