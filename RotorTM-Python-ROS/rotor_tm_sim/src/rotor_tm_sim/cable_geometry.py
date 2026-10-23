"""Quasi-static display geometry only; does not add rope wave dynamics."""
import numpy as np

def cable_curve(start,end,length,samples=33,ground=None):
    a=np.asarray(start,dtype=float);b=np.asarray(end,dtype=float)
    delta=b-a;distance=np.linalg.norm(delta)
    if length<=distance+1e-9:
        return a+np.linspace(0,1,samples)[:,None]*delta
    if ground is not None and min(a[2],b[2])<.15:
        # Length-preserving lateral slack curve above a plane; display only.
        t=np.linspace(0,1,samples);base=a+t[:,None]*delta
        normal=np.array([-delta[1],delta[0],0.]);normal/=max(np.linalg.norm(normal),1e-12)
        lo=0.;hi=length
        for _ in range(40):
            amp=(lo+hi)/2;curve=base+amp*np.sin(np.pi*t)[:,None]*normal
            if np.linalg.norm(np.diff(curve,axis=0),axis=1).sum()>length:hi=amp
            else:lo=amp
        return base+((lo+hi)/2)*np.sin(np.pi*t)[:,None]*normal
    horizontal=np.linalg.norm(delta[:2]);vertical=delta[2]
    if horizontal<1e-8:
        # Degenerate vertical catenary: two hanging legs, including the fold.
        low=(a[2]+b[2]-length)/2
        first=a[2]-low
        n1=max(2,min(samples-1,int(round((samples-1)*first/length))+1))
        corner=a.copy();corner[2]=low
        return np.vstack([np.linspace(a,corner,n1),np.linspace(corner,b,samples-n1+1)[1:]])
    target=np.sqrt(length*length-vertical*vertical)/horizontal
    lo=1e-9;hi=50.
    for _ in range(65):
        u=(lo+hi)/2
        if np.sinh(u)/u>target:hi=u
        else:lo=u
    c=horizontal/(lo+hi)
    x0=horizontal/2-c*np.arctanh(vertical/length)
    s0=c*np.sinh(-x0/c)
    x=x0+c*np.arcsinh((s0+np.linspace(0,length,samples))/c)
    z=a[2]+c*(np.cosh((x-x0)/c)-np.cosh(-x0/c))
    points=np.column_stack([a[:2]+x[:,None]*delta[:2]/horizontal,z])
    points[0]=a;points[-1]=b
    return points

def cable_marker_segments(vertices,tensions):
    """Return actual model segments, or a dashed connector for unresolved slack.

    A dashed connector is explicitly NOT a prediction of cable shape or length.
    Distributed-node models retain their integrated vertices unchanged.
    """
    p=np.asarray(vertices,dtype=float);t=np.asarray(tensions,dtype=float)
    if len(p)>2:return [(p[i].copy(),p[i+1].copy()) for i in range(len(p)-1)],True
    if float(t[0])>1e-5:return [(p[0].copy(),p[1].copy())],True
    delta=p[1]-p[0]
    return [(p[0]+a*delta,p[0]+b*delta) for a,b in zip(np.arange(0.,1.,.125),np.arange(.0625,1.,.125))],False