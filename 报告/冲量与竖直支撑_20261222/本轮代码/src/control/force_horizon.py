"""E18. Receding-horizon common thrust correction with a vertical impulse budget."""
import numpy as np
from numba import njit


@njit(cache=True)
def plan(x,v,R,cable,meas,ref,mem,force,center,cap,p,active):
    # Damped two-mass model in route-relative coordinates. Each coordinate
    # is affine in a constant collective horizontal input per vehicle.
    # Integrate the state and its sensitivity together, no finite differences.
    prior=center*min(1.,p[21]/max(1.e-9,np.linalg.norm(center)))
    h=mem[32,:2].copy()
    n=h/max(1.,np.linalg.norm(h))
    cmz=(45.*v[0,2]+65.*(v[1,2]+v[2,2]+v[3,2]))/240.-ref[5]
    mem[55,0]+=.05*(cmz-mem[55,0])
    ez=x[0,2]-ref[2]
    # Vertical projection cost due to the non-common part of the three tilts.
    spread=0.
    for i in range(3):
        diff=force[i,:2]-center
        spread+=diff@diff/(2*cap)
    depth=ez+p[51]*mem[55,0]
    net=3*cap-2354.4+mem[2,2]-240.*ref[8]-spread
    radius=np.sqrt(max(0.,(net+2.*240.*(depth+p[52])/(p[51]**2))*2.*cap/3.))
    mem[56,0]=net
    mem[56,1]=radius
    mem[56,2]=depth
    candidate=prior.copy()
    if active>0. and p[44]>0.:
        for j in range(2):
            x0=x[0,j]-ref[j]
            w=v[0,j]-ref[3+j]
            u=0.
            T=0.
            H=0.
            D=0.
            a=ref[6+j]
            for i in range(3):
                u+=v[1+i,j]/3.
                T+=meas[i]*cable[i,j]
                H+=mem[28,i]*R[1+i,j,2]/3.
                # Inertial derivative of thrust axis.
                D+=mem[28,i]*(v[i+5,(j+1)%3]*R[i+1,(j+2)%3,2]-v[i+5,(j+2)%3]*R[i+1,(j+1)%3,2])/3.
            u-=ref[3+j]
            # Do not count load self-motion drag twice.
            drag=18.+12.*n[j]**2
            base=mem[40,j]
            innovation=mem[39,j]+drag*w-base
            X=W=U=C=B=0.
            ff=0.
            gg=1.e-6
            dt=.1
            decay=1.
            for k in range(int(p[45])):
                # Critically damped attitude dynamics, analytic step response.
                t=(k+.5)*dt
                damp=np.exp(-7.*t)
                angle=(1.+7.*t)*damp
                thrust=angle*H+t*damp*D
                # Transport of the tension vector by relative motion.
                air=base+decay*innovation
                decay*=p[46]
                aw=(T+air-drag*w)/45.-a
                au=(3.*thrust-T+.18*base)/195.-a
                A=(C-drag*W)/45.
                G=(3.*(1.-angle)-C)/195.
                x0+=dt*(w+.5*dt*aw)
                X+=dt*(W+.5*dt*A)
                T+=dt*90.*(u-w+.5*dt*(au-aw))
                C+=dt*90.*(U-W+.5*dt*(G-A))
                u+=dt*au
                U+=dt*G
                w+=dt*aw
                W+=dt*A
                # Velocity errors are normalized accumulated impulse errors.
                ff+=X*x0+p[47]*W*w+.04*U*u+p[48]*C*(T+air-45.*a)
                gg+=X*X+p[47]*W*W+.04*U*U+p[48]*C*C
            candidate[j]=-ff/gg
    mem[57,:2]=candidate
    change=candidate-prior
    change+=(p[49]-1.)*n*(n@change)
    # Residual between fast and slew-constrained predictions bypasses the slow
    # channel only in the tilt allocation. Keep the same horizontal budget.
    desired=mem[40,:2]-mem[39,:2]
    trans=desired-n*(n@desired)
    residual=desired-trans
    mem[63,:2]+=.10*(p[55]*trans+p[56]*residual-mem[63,:2])
    wish=prior+active*(p[44]*change+mem[63,:2])
    # Soft radial projection. Limiting radius zero never cancels all lift.
    size=np.linalg.norm(wish)
    safe=min(p[21],max(40.,radius))
    amount=active*p[50]*max(0.,size-safe)
    wish*=min(1.,max(0.,size-amount)/max(1.e-9,size),p[21]/max(1.e-9,size))
    mem[58,:2]=wish
    mem[58,2]=amount
    mem[59,:2]=prior
    return wish
