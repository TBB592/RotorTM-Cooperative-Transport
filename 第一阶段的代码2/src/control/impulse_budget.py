"""Shared, measurement-only candidate. SI units. JIT is warmed before flight."""
import numpy as np
from numba import njit

# 0..11 match E15. 12 observer, 13 force limit, 14 tilt equilibrium,
# 15 matched spread, 16 risk governor, 17 reserved, 18 spatial lead,
# 19 separation, 20 internal formation, 21 sustainable xy, 22 moment damping.
OPTIONS=[51.,1.,85.,135.,750.,.32,.7,.7,2.,.35,23.,65.,
         .027,280.,.8,1.,1.,0.,4.,140.,1.2,78.,20.,1.,1.,1.,0.,0.]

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
    mem[1]+=opts[12]*(impulse-mem[1])
    mem[2]+=opts[12]*(mem[1]-mem[2])
    # Causal spatial innovation. Only measured velocity, tension, axes
    # and the modeled thrust history. No inflow, map, slot or actuator truth.
    if mem[29,0]==0:
        mem[10:13]=v[1:4]
        mem[28]=788.
        mem[29,0]=1.
    along=ref[3:5].copy()
    along/=max(.25,np.linalg.norm(along))
    gradient=np.zeros(2)
    for i in range(3):
        thrust=mem[16+i].copy()
        if mem[29,0]<6:thrust=R[i+1,:,2]*788.
        residual=6500.*(v[i+1]-mem[10+i])+meas[i]*cable[i]-thrust
        mem[10+i]=v[i+1]
        mem[13+i]+=.02*(residual-mem[13+i])
        gradient+=((x[i+1,:2]-x[0,:2])@along)*mem[13+i,:2]/4.8
    mem[29,0]+=1
    mem[30,:2]+=.03*(gradient-mem[30,:2])
    ahead=mem[30,:2].copy()
    ahead*=max(0.,1.-1.5/max(1e-8,np.linalg.norm(ahead)))
    wind=mem[2].copy()
    wind[:2]+=opts[18]*ahead
    wind[:2]+=opts[27]*(mem[1,:2]-mem[2,:2])
    wind*=min(1.,opts[13]/max(np.linalg.norm(wind),1e-6))
    radial=mem[8,0]
    radial+=.005*(opts[0]-radial)
    mem[8,0]=radial
    # Slow balance of top attachment torque and radial prestress.
    mem[32]+=.016*(wind-mem[32])
    h=mem[32,:2]
    theta=opts[14]*np.arctan2(np.linalg.norm(h),441.45+4.2*radial)
    along=h/max(1.e-7,np.linalg.norm(h))
    angles[:2]-=np.sin(theta)*np.array([along[1],-along[0]])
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
        # Hold horizontal footprint as the mean line inclines.
        stretch=min(1.48,1.+opts[15]*.9*(np.linalg.norm(h)/441.)**2)
        line[:2]+=(stretch-1.)*rho[i,:2]*radial/1.4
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
    # Shape differential motion using only relative aircraft positions and velocities.
    mix=opts[20]*min(1.,np.linalg.norm(h)/100.)
    center=(force[0,:2]+force[1,:2]+force[2,:2])/3.
    for i in range(3):
        j=(i+1)%3
        dp=x[i+1,:2]-x[j+1,:2]
        dv=v[i+1,:2]-v[j+1,:2]
        impulse=(105.*(dp-2.17*(rho[i,:2]-rho[j,:2]))+132.*dv)*mix/3.
        force[i,:2]-=impulse
        force[j,:2]+=impulse
    for i in range(3):
        force[i,:2]+=mix*(center+rho[i,:2]*radial/1.4-force[i,:2])*.7
    projected=10.
    for i in range(3):
        j=(i+1)%3
        dp=x[i+1,:2]-x[j+1,:2]
        dv=v[i+1,:2]-v[j+1,:2]
        d=np.linalg.norm(dp)
        normal=dp/max(.01,d)
        # One-second lookahead including 250 ms tilt response.
        rel=((force[i,:2]-force[j,:2])-meas[i]*cable[i,:2]+meas[j]*cable[j,:2])/65.
        d1=d+normal@dv+.28*(normal@rel)
        projected=min(projected,d1)
        offset=opts[19]*opts[25]*min(.6,max(0.,4.85-d1))*normal
        force[i,:2]+=offset
        force[j,:2]-=offset
    center=(force[0,:2]+force[1,:2]+force[2,:2])/3.
    total=np.linalg.norm(center)
    bounded=center*min(1.,opts[21]/max(1e-6,total))
    # Optional low pass on the common tilt demand.
    mem[33,1:]+=.025*(bounded-mem[33,1:])
    for i in range(3):force[i,:2]+=bounded-center+opts[26]*(mem[33,1:]-bounded)
    # Common vertical channel with measured thrust axes.
    common=784.8+80.*a[2]-wind[2]/3.-opts[2]*er[2]-opts[3]*ev[2]
    # Avoid spending upward impulse to damp an internal oscillation.
    # The system momentum separates collective translation from relative cable motion.
    cmv=(45.*v[0,2]+65.*(v[1,2]+v[2,2]+v[3,2]))/240.
    mem[33,0]+=.07*((cmv-ref[5])-mem[33,0])
    active=min(1.,max(0.,(np.linalg.norm(h)-22.)/50.))
    collective=784.8+80.*a[2]-wind[2]/3.-opts[2]*er[2]-opts[3]*mem[33,0]
    common+=active*opts[23]*max(0.,collective-common)
    # Tensions enter indirectly through the impulse residual and relative geometry.
    gap=np.empty(3)
    lean=np.empty(3)
    for i in range(3):
        lean[i]=R[i+1,2,2]
        gap[i]=cap*lean[i]-common
    relative=feedback[:,2]-np.mean(feedback[:,2])
    for i in range(3):
        relative[i]+=opts[22]*(rho[i,0]*v[4,1]-rho[i,1]*v[4,0])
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
    for i in range(9):mem[16+i]=mem[19+i]
    mem[28]+=.18126925*(U-mem[28])
    for i in range(3):mem[25+i]=R[i+1,:,2]*mem[28,i]
    # Estimated vertical capability at the candidate attitude.
    support=wind[2]-2354.4-240.*a[2]
    for i in range(3):
        support+=cap*force[i,2]/max(1.,np.linalg.norm(force[i]))
    mem[31,0]+=.04*(support-mem[31,0])
    mem[31,1]+=.04*(projected-mem[31,1])
    risk=max((-mem[31,0]-3.)/25.,(4.99-mem[31,1])/.34)
    mem[9,0]=max(.992*mem[9,0],min(1.,max(0.,risk)))
    mem[9,1]=1.-opts[9]*min(1.,max(opts[16]*mem[9,0],(np.linalg.norm(wind[:2])-opts[10])/opts[11]))
    # Acceleration-constrained progress recovery. A gain of 0 disables this ablation.
    debt=-mem[33,0]-.65*er[2]-.6*min(0.,mem[31,0]/240.)
    mem[31,2]=debt
    if ref[5]>.05:
        mem[9,1]=max(.22,mem[9,1]-opts[24]*active*min(.65,max(-.18,debt)*1.7))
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
    mem=np.zeros((34,3))
    mem[31,1]=6.
    mem[8,0]=147.15*np.tan(np.deg2rad(25.))
    mem[3:6]=rho*mem[8,0]/1.4
    mem[3:6,2]=784.8
    return mem
