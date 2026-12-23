"""Shared, measurement-only candidate. SI units. JIT is warmed before flight."""
import numpy as np
from numba import njit

@njit(cache=True)
def core(x,v,R,rho,meas,ref,mem,K,plane,opts,cap):
    # v[4:] are angular velocities in world axes.
    er=x[0]-ref[:3]
    ev=v[0]-ref[3:6]
    a=ref[6:9]
    angles=.5*np.array([R[0,2,1]-R[0,1,2],R[0,0,2]-R[0,2,0],R[0,1,0]-R[0,0,1]])
    cable=np.empty((3,3))
    diff=np.empty((3,3))
    for i in range(3):
        arm=R[0]@rho[i]
        line=x[i+1]-x[0]-arm
        cable[i]=line/np.linalg.norm(line)
        w=v[i+1]-v[0]-np.cross(v[4],arm)
        diff[i]=w-cable[i]*(cable[i]@w)
    # Discrete momentum observer: low-pass external force without differentiating position.
    impulse=45.*(v[0]-mem[0])*100.+np.array([0.,0.,441.45])-cable.T@meas
    mem[0]=v[0]
    mem[1]+=.035*(impulse-mem[1])
    mem[2]+=.032*(mem[1]-mem[2])
    wind=mem[2].copy()
    wind*=min(1.,175./max(np.linalg.norm(wind),1e-6))
    radial=mem[8,0]
    radial+=.005*(opts[0]-radial)
    mem[8,0]=radial
    force=np.empty((3,3))
    goal=np.empty((3,3))
    state=np.zeros(36)
    state[:3]=er
    state[3:6]=angles
    state[12:15]=ev
    state[15:18]=v[4]
    for i in range(3):
        line=rho[i]*radial/1.4
        line[2]=147.15
        line+=15.*a-wind*opts[1]/3.
        goal[i]=line
        n=line/np.linalg.norm(line)
        state[6+2*i:8+2*i]=plane[i]@(5*(cable[i]-n))
        state[18+2*i:20+2*i]=plane[i]@diff[i]
        force[i]=line+65.*a
        force[i,2]+=637.65
        direction=R[i+1,:,2].copy()
        state[24+2*i:26+2*i]=(direction*np.linalg.norm(force[i])-force[i])[:2]
        state[30+2*i:32+2*i]=np.cross(v[i+5],direction)[:2]*790.
    feedback=-(K@state).reshape(3,3)
    force+=feedback
    # Common vertical channel with integral anti-windup. Actual measured thrust axes.
    common=784.8+80.*a[2]-wind[2]/3.-opts[2]*er[2]-opts[3]*ev[2]
    # Tensions enter indirectly through the impulse residual and relative geometry.
    gap=np.empty(3)
    lean=np.empty(3)
    for i in range(3):
        lean[i]=R[i+1,2,2]
        gap[i]=cap*lean[i]-common
    relative=feedback[:,2]-np.mean(feedback[:,2])
    requested=common+relative
    # Priority on total vertical force. Redistribute residual onto free aircraft.
    zmax=cap*lean
    z=np.minimum(requested,zmax)
    loss=common*3.-np.sum(z)
    if loss>0:
        for i in range(3):
            free=z<zmax-1.e-9
            if not np.any(free):break
            z=np.minimum(z+loss/np.sum(free),zmax)
            loss=common*3.-np.sum(z)
    U=z/lean
    # Rate-limited attitude reference, downstream geometric torque constraint.
    for i in range(3):
        d=force[i]-mem[3+i]
        mem[3+i]+=d*min(1.,opts[4]*.01/max(1.e-8,np.linalg.norm(d)))
    return U,mem[3:6].copy(),goal,common,np.sum(gap),np.linalg.norm(wind[:2])


def gains(opts,rho):
    from reserve_tracking import tangent_gain
    from types import SimpleNamespace as NS
    p=NS(mass=45.,I=np.diag([37.5,63.75,93.75]),rho_vec_list=rho.T,cable_length=np.full(3,5.))
    u=[NS(mass=65.) for _ in range(3)]
    spread=rho*opts[0]/1.4
    spread[:,2]=147.15
    plane,K=tangent_gain(p,u,spread,opts[5:9])
    K[:,[2,14]]=0.
    return np.ascontiguousarray(K),np.ascontiguousarray(plane)


def initial(rho):
    mem=np.zeros((10,3))
    mem[8,0]=147.15*np.tan(np.deg2rad(25.))
    mem[3:6]=rho*mem[8,0]/1.4
    mem[3:6,2]=784.8
    return mem
