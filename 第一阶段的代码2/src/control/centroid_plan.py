"""E19. Predict the mass centroid and relative support geometry independently."""
import numpy as np
from numba import njit
from force_horizon import plan as previous


@njit(cache=True)
def axis_solution(e, vc, r, dr, mount, mount_rate, T, H, dH, a, drag, base, innovation,
                  stiffness, target, p):
    # e: CM error. r: UAV centroid minus box. Support projection = r - mount.
    # Affine response to a constant per-aircraft lateral tilt force c.
    ratio=195./240.
    dt=.1
    E=V=P=W=0.
    f=0.
    g=1.e-6
    r0=r
    fcm=gcm=fswing=gswing=0.
    decay=1.
    for k in range(int(p[45])):
        t=k*dt
        dmount=p[59]*mount_rate*np.sin(3.*t)*np.exp(-1.3*t)/3.
        now=(t+.5*dt)
        factor=np.exp(-7.*now)
        coeff=(1.+7.*now)*factor
        thrust=coeff*H+now*factor*dH
        cable=T+stiffness*(r-r0-dmount)
        load=base+innovation*decay-drag*(vc-ratio*dr)
        decay*=p[46]
        dc=stiffness*P
        dl=-drag*(V-ratio*W)
        upper=3.*thrust+.18*base
        ac=(upper+load)/240.-a
        ar=(upper-cable)/195.-(load+cable)/45.
        A=(3.*(1.-coeff)+dl)/240.
        B=(3.*(1.-coeff)-dc)/195.-(dl+dc)/45.
        e+=dt*(vc+.5*dt*ac)
        vc+=dt*ac
        r+=dt*(dr+.5*dt*ar)
        dr+=dt*ar
        E+=dt*(V+.5*dt*A)
        V+=dt*A
        P+=dt*(W+.5*dt*B)
        W+=dt*B
        # Absolute payload tracking and equilibrium-centered shape errors.
        ex=e-ratio*r
        vx=vc-ratio*dr
        dx=E-ratio*P
        dv=V-ratio*W
        f+=dx*ex+p[47]*dv*vx
        g+=dx*dx+p[47]*dv*dv
        fcm+=E*(e-ratio*target)+p[60]*V*vc
        gcm+=E*E+p[60]*V*V
        fswing+=P*(r-target)+p[61]*W*dr
        gswing+=P*P+p[61]*W*W
    u=-(f+p[57]*fcm+p[58]*fswing)/(g+p[57]*gcm+p[58]*gswing)
    return u,e+E*u,r+P*u,E,P


@njit(cache=True)
def plan(x,v,R,cable,meas,ref,mem,force,center,cap,p,active,goal):
    old=previous(x,v,R,cable,meas,ref,mem,force,center,cap,p,active)
    if active<=0. or p[62]==0.:
        return old
    n=mem[32,:2].copy()
    n/=max(1.,np.linalg.norm(n))
    prop=np.empty(2)
    ratio=195./240.
    stiffness=min(140.,max(65.,meas.sum()/5.))
    for j in range(2):
        # Mean attachment arm is 0.5 m along the load z axis.
        mount=.5*R[0,j,2]
        rate=.5*(v[4,(j+1)%3]*R[0,(j+2)%3,2]-v[4,(j+2)%3]*R[0,(j+1)%3,2])
        r=dr=T=H=dH=aim=0.
        for i in range(3):
            r+=(x[i+1,j]-x[0,j])/3.
            dr+=(v[i+1,j]-v[0,j])/3.
            T+=meas[i]*cable[i,j]
            H+=mem[28,i]*R[i+1,j,2]/3.
            dH+=mem[28,i]*(v[i+5,(j+1)%3]*R[i+1,(j+2)%3,2]-v[i+5,(j+2)%3]*R[i+1,(j+1)%3,2])/3.
            aim+=5.*goal[i,j]/np.linalg.norm(goal[i])/3.
        e=x[0,j]-ref[j]+ratio*r
        w=v[0,j]-ref[3+j]
        drag=18.+12.*n[j]**2
        base=mem[40,j]
        innovation=mem[39,j]+drag*w-base
        target=mount+aim
        c,ec,rp,E,P=axis_solution(e,w+ratio*dr,r,dr,mount,rate,T,H,dH,ref[j+6],drag,
                                     base,innovation,stiffness,target,p)
        prop[j]=c
        mem[64,j]=e
        mem[65,j]=r
        mem[66,j]=target
        mem[67,j]=ec
        mem[68,j]=rp
        mem[69,j]=E
        mem[70,j]=P
    # Blend a projected common input, never the measured load position.
    mem[71,:2]=prop
    delta=prop-mem[59,:2]
    delta+=(p[63]-1.)*n*(n@delta)
    wish=mem[59,:2]+active*(p[44]*delta+p[64]*mem[63,:2])
    norm=max(1.e-9,np.linalg.norm(wish))
    radius=min(p[21],max(40.,mem[56,1]))
    cut=active*p[50]*max(0.,norm-radius)
    wish*=min(p[21]/norm,1.-cut/norm)
    # Evaluate the angular tube with measured tangent motion. Use the same
    # independently allocated force reference in both predictors.
    risk=0.
    restore=np.zeros(2)
    for i in range(3):
        arm=x[i+1]-x[0]-5.*cable[i]
        rel=v[i+1]-v[0]-np.cross(v[4],arm)
        dq=(rel-cable[i]*(rel@cable[i]))*.2
        q=cable[i]+p[65]*dq
        q/=np.linalg.norm(q)
        axis=goal[i]/np.linalg.norm(goal[i])
        dev=q-axis
        deg=np.linalg.norm(dev)*57.296
        risk=max(risk,deg)
        restore+=dev[:2]*(max(0.,deg-p[66])/max(1.e-5,deg))/3.
    gate=max(0.,min(1.,(risk-p[66])/p[67]))
    mem[73,0]=max(mem[73,0]*p[68],gate)
    mem[73,1]=risk
    weight=p[62]*(1.-p[69]*mem[73,0])
    mem[73,2]=weight
    result=old+weight*(wish-old)-p[70]*active*restore
    result*=min(1.,p[21]/max(1.e-8,np.linalg.norm(result)))
    mem[58,:2]=result
    mem[58,2]=(1.-weight)*mem[58,2]+weight*cut
    mem[72,:2]=old
    return result
