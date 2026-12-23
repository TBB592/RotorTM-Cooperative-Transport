"""Shared, measurement-only candidate. SI units. JIT is warmed before flight."""
from centroid_plan import plan
import numpy as np
from numba import njit

# 0..11 match E15. 12 observer, 13 force limit, 14 tilt equilibrium,
# 15 matched spread, 16 risk governor, 17 reserved, 18 spatial lead,
# 19 separation, 20 internal formation, 21 sustainable xy, 22 moment damping.
# 23..27 inherited CM and differential feedback switches. 28..30 fast
# impulse, trend and blending. 31..33 tension residual, horizon and spread.
# 34 release, 35..36 transverse and longitudinal rate terms. 37..40
# directional lead and relative-air correction. 41..42 slew budgets.
OPTIONS=[51.,1.,85.,135.,750.,.32,.7,.7,2.,.32,23.,65.,
         .027,245.,.8,1.,1.,0.,5.,140.,1.2,90.,20.,1.,1.1,1.,0.,0.,
         .115,.24,.05,.85,.18,1.,1.1,125.,-40.,.13,.07,-.25,.5,60.,410.,0.]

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
    mem[34]+=opts[28]*(impulse-mem[34])
    mem[35]+=opts[28]*(mem[34]-mem[35])
    mem[36]+=.035*(mem[35]-mem[36])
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
    # Bounded short-horizon impulse forecast, fast and slow channels.

    trend=mem[35,:2]-mem[36,:2]
    alpha=min(1.,max(0.,(np.linalg.norm(mem[32,:2])-18.)/36.))
    forecast=mem[35,:2]+opts[29]*trend
    forecast*=min(1.,305./max(np.linalg.norm(forecast),1.e-6))
    mem[39,:2]=forecast
    n=mem[32,:2].copy()
    n/=max(1.,np.linalg.norm(n))
    change=forecast-mem[2,:2]
    wind[:2]+=alpha*(opts[30]*change+opts[37]*n*(n@change))
    wind[:2]+=alpha*opts[38]*mem[32,:2]
    # Estimate drag at the reference velocity using measured relative motion.
    # D = c sum_j(A_j |R_j^T r|) r has a radial inverse. Decouple self-motion.
    speed=mem[35].copy()
    fbody=np.abs(R[0].T@speed)
    speed/=max(1.,np.sqrt(.643125*(3.*fbody[0]+4.*fbody[1]+12.*fbody[2])))
    speed+=ev
    mem[50]+=.038*(speed-mem[50])
    smooth=mem[50].copy()
    body=np.abs(R[0].T@smooth)
    flow=.643125*(3.*body[0]+4.*body[1]+12.*body[2])*smooth
    compensation=flow[:2]-mem[2,:2]
    wind[:2]+=alpha*(opts[39]*compensation+opts[40]*n*(n@compensation))
    mem[51,:2]=wind[:2]
    dw=wind[:2]-mem[40,:2]
    wind[:2]=mem[40,:2]+dw*min(1.,opts[41]*.01/max(np.linalg.norm(dw),1.e-8))
    mem[40,:2]=wind[:2]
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
        axis=line/np.linalg.norm(line)
        state[6+2*i:8+2*i]=plane[i]@(5*(cable[i]-axis))
        state[18+2*i:20+2*i]=plane[i]@diff[i]
        force[i]=line+65.*a
        force[i,2]+=637.65
        direction=R[i+1,:,2].copy()
        state[24+2*i:26+2*i]=(direction*np.linalg.norm(force[i])-force[i])[:2]
        state[30+2*i:32+2*i]=np.cross(v[i+5],direction)[:2]*790.
    # Advance the estimated line to the response horizon before comparing
    # the measured scalar tension projected along that line to its goal.
    common_error=np.zeros(2)
    for i in range(3):
        t=meas[i]
        m=cable[i]*t
        mem[43+i]+=.09*(m-mem[43+i])
        q=cable[i]+opts[32]*diff[i]/5.
        q/=np.linalg.norm(q)
        residual=goal[i,:2]-q[:2]*np.linalg.norm(mem[43+i])
        mem[46+i,:2]=residual
        mem[42,i]=np.linalg.norm(m-goal[i])
        common_error+=residual/3.
    mem[41,:2]=common_error
    feedback=-(K@state).reshape(3,3)
    for i in range(3):
        feedback[i,:2]+=alpha*(opts[31]*common_error+opts[33]*(mem[46+i,:2]-common_error))
    feedback[:,:2]+=alpha*opts[35]*(ev[:2]-n*(ev[:2]@n))
    feedback[:,:2]+=alpha*opts[36]*n*(ev[:2]@n)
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
    # Activate the extra prediction only for residuals beyond expected still-air drag.
    vel=v[0]
    area=np.abs(R[0].T@vel)
    still=-.643125*(3.*area[0]+4.*area[1]+12.*area[2])*vel
    mem[60]+=.027*(still-mem[60])
    mem[61]+=.027*(mem[60]-mem[61])
    extra=np.linalg.norm(mem[2,:2]-mem[61,:2])
    mem[62,0]=max(.992*mem[62,0],min(1.,max(0.,(extra-22.)/55.)))
    bounded=plan(x,v,R,cable,meas,ref,mem,force,center,cap,opts,mem[62,0],goal)
    # Optional low pass on the common tilt demand.
    mem[33,1:]+=.025*(bounded-mem[33,1:])
    for i in range(3):force[i,:2]+=bounded-center+opts[26]*(mem[33,1:]-bounded)
    # Candidate attitude damping with a common force increment budget
    for i in range(3):
        v0=mem[3+i,:2].copy()
        delta=force[i,:2]-v0
        force[i,:2]=v0+delta*min(1.,opts[42]*.01/max(np.linalg.norm(delta),1e-7))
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
    # Protect altitude when shrinking direction cosines consume available thrust.
    common+=opts[53]*active*min(12.,max(0.,-mem[56,0]+.0019*(mem[58,:2]@mem[58,:2]))/3.)
    gap=cap*lean-common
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
    mem[49,0]=max(active,.998*mem[49,0])
    if ref[5]>.08:
        mem[9,1]=max(.2,mem[9,1]-opts[34]*(mem[49,0]-active)*max(0.,min(.65,1.3*debt)))
    if ref[5]>.08:
        risk_z=min(1.,max(0.,-mem[56,2]/.4))
        mem[9,1]=max(.20,mem[9,1]-opts[54]*mem[62,0]*risk_z)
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
    mem=np.zeros((74,3))
    mem[31,1]=6.
    mem[8,0]=147.15*np.tan(np.deg2rad(25.))
    mem[3:6]=rho*mem[8,0]/1.4
    mem[3:6,2]=784.8
    return mem
