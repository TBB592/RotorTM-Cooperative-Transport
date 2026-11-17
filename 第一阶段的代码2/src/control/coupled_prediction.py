"""Taut load/cable predictor derived from the pinned RotorTM mass equations.

World forces are inputs: UAV attitude tracking is idealized in this predictor,
but the independent RotorTM plant retains all UAV attitude dynamics.
"""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import numpy as np
import casadi as ca


def hat(v):
    return ca.vertcat(ca.horzcat(0,-v[2],v[1]),ca.horzcat(v[2],0,-v[0]),ca.horzcat(-v[1],v[0],0))


def rotation(q):
    q=q/ca.sqrt(ca.dot(q,q));h=hat(q[1:4])
    return ca.DM.eye(3)+2*h@h+2*q[0]*h


def inverse3(A):
    """Algebraic 3x3 inverse; avoids expanding a generic 6x6 QR derivative."""
    a,b,c=A[:,0],A[:,1],A[:,2]
    return ca.vertcat(ca.cross(b,c).T,ca.cross(c,a).T,ca.cross(a,b).T)/ca.dot(a,ca.cross(b,c))


class CoupledPrediction:
    def __init__(self,p,u,dt=.1):
        self.p,self.u,self.n,self.dt=p,u,len(u),float(dt)
        self.nx=13+6*self.n;self.nu=3*self.n
        x=ca.SX.sym('state',self.nx);f=ca.SX.sym('world_forces',self.nu)
        w=ca.SX.sym('generalized_force_bias',3)
        R=rotation(x[6:10]);omega=x[10:13];W=hat(omega)
        ML=p.mass*ca.DM.eye(3);C=ca.SX.zeros(3,3);D=ca.SX.zeros(3,3);E=ca.SX.zeros(3,3)
        F=ca.SX.zeros(3);M=ca.SX.zeros(3);positions=[];velocities=[]
        for i,q in enumerate(u):
            rho=ca.DM(p.rho_vec_list[:,i]);H=hat(rho)
            xi=x[13+6*i:16+6*i];d=x[16+6*i:19+6*i];P=xi@xi.T
            force=f[3*i:3*i+3];mass=float(q.mass);L=float(p.cable_length[i])
            omega_c=ca.cross(xi,d)
            attach_force=P@force-mass*L*ca.dot(omega_c,omega_c)*xi-mass*P@R@W@W@rho
            F+=attach_force;M+=H@R.T@attach_force
            ci=mass*H@R.T@P
            ML+=mass*P;C+=ci;D-=ci.T;E+=ci@R@H
            positions.append(x[:3]+R@rho-L*xi)
            velocities.append(x[3:6]+R@W@rho-L*d)
        inertia=ca.DM(p.I)
        # Exact Schur complement of the same coupled mass matrix, as in upstream.
        invML=inverse3(ML)
        F=F+w
        alpha=inverse3(inertia+C@invML@D-E)@(M-C@invML@F-ca.cross(omega,inertia@omega))
        ag=invML@(F+D@alpha)
        q=x[6:10];qw=q[0];qv=q[1:]
        qdot=.5*ca.vertcat(-ca.dot(qv,omega),qw*omega+ca.cross(qv,omega))+2*(1-ca.dot(q,q))*q
        dx=[x[3:6],ag-ca.DM([0,0,p.grav]),qdot,alpha];tensions=[]
        for i,q in enumerate(u):
            xi=x[13+6*i:16+6*i];d=x[16+6*i:19+6*i];rho=ca.DM(p.rho_vec_list[:,i])
            mass=float(q.mass);L=float(p.cable_length[i]);force=f[3*i:3*i+3]
            attach=ag+R@(hat(alpha)+W@W)@rho
            tension=mass*(L*ca.dot(d,d)+ca.dot(xi,attach))-ca.dot(xi,force)
            dd=(attach-force/mass-tension*xi/mass)/L
            dx.extend([d,dd]);tensions.append(tension)
        self.force_sensitivity=ca.Function('force_sensitivity',[x,f],[ca.jacobian(ag,w)])
        self.disturbed_f=ca.Function('coupled_eom_disturbed',[x,f,w],[ca.vertcat(*dx),ca.vertcat(*tensions),ca.horzcat(*positions),ca.horzcat(*velocities)])
        self.f=ca.Function('coupled_eom',[x,f],list(self.disturbed_f(x,f,ca.SX.zeros(3))))
        h=self.dt;k1=self.disturbed_f(x,f,w)[0];k2=self.disturbed_f(x+h*k1/2,f,w)[0];k3=self.disturbed_f(x+h*k2/2,f,w)[0];k4=self.disturbed_f(x+h*k3,f,w)[0]
        xp=x+h*(k1+2*k2+2*k3+k4)/6
        # Manifold retraction only inside the predictor, never the true plant.
        parts=[xp[:6],xp[6:10]/ca.norm_2(xp[6:10]),xp[10:13]]
        for i in range(self.n):
            xi=xp[13+6*i:16+6*i];xi=xi/ca.norm_2(xi);d=xp[16+6*i:19+6*i]
            parts.extend([xi,d-xi*ca.dot(xi,d)])
        self.disturbed_transition=ca.Function('coupled_rk4_disturbed',[x,f,w],[ca.vertcat(*parts)])
        self.transition=ca.Function('coupled_rk4',[x,f],[self.disturbed_transition(x,f,ca.SX.zeros(3))])

    def pack(self,full):
        from rotor_tm_utils import utilslib
        full=np.asarray(full,float);R=utilslib.QuatToRot(full[6:10]);omega=full[10:13]
        pieces=[full[:13].copy()]
        for i in range(self.n):
            rho=self.p.rho_vec_list[:,i];L=self.p.cable_length[i];start=13*(i+1)
            delta=full[:3]+R@rho-full[start:start+3];xi=delta/np.linalg.norm(delta)
            d=(full[3:6]+R@np.cross(omega,rho)-full[start+3:start+6])/L
            pieces.extend([xi,d-xi*(xi@d)])
        state=np.concatenate(pieces)
        if not np.isfinite(state).all():raise ValueError('预测初始状态非有限')
        return state

    def evaluate(self,x,f,disturbance=None):
        a,b,c,d=self.f(x,f) if disturbance is None else self.disturbed_f(x,f,disturbance)
        return {'derivative':np.asarray(a).ravel(),'tensions':np.asarray(b).ravel(),
                'uav_positions':np.asarray(c).T,'uav_velocities':np.asarray(d).T}

    def step(self,x,f,disturbance=None):
        return np.asarray(self.transition(x,f) if disturbance is None else self.disturbed_transition(x,f,disturbance)).ravel()
