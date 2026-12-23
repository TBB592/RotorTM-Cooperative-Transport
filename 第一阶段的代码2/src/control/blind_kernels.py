"""Three-aircraft only. Same measured feedback equations as synchronous_transport.
No fastmath. Compile and warm up before sampling any control periods.
"""
import numpy as np
from numba import njit

@njit
def attitude(q):
    a,b,c,d=q/np.sqrt(np.sum(q*q))
    h=np.array([[0.,-d,c],[d,0.,-b],[-c,b,0.]])
    return np.eye(3)+2*(h@h)+2*a*h

@njit
def geometry(packet,arms,length):
    R=np.empty((4,3,3))
    for i in range(4):
        R[i]=attitude(packet[i,6:10])
    q=np.empty((3,3))
    dq=np.empty_like(q)
    P=np.empty((3,3,3))
    for i in range(3):
        arm=arms[i]
        d=packet[0,:3]+R[0]@arm-packet[i+1,:3]
        q[i]=d/np.sqrt(d@d)
        P[i]=np.outer(q[i],q[i])
        dq[i]=(packet[0,3:6]+R[0]@np.cross(packet[0,10:13],arm)-packet[i+1,3:6])/length[i]
    return R,q,dq,P

def feedback(x,p,ref):
    if p.nquad!=3 or not np.isfinite(x).all():raise ValueError('仅支持三机有效测量')
    packet=x.reshape(4,13)
    R,q,dq,P=geometry(packet,np.ascontiguousarray(p.rho_vec_list.T),np.asarray(p.cable_length).ravel())
    def body(i):
        s=packet[i]
        return dict(pos=s[:3,None],vel=s[3:6,None],quat=s[6:10,None],omega=s[10:,None],
                    rot=R[i],yaw_des=0.,yawdot_des=0.)
    pl=body(0)
    for key,v in zip(('pos_des','vel_des','acc_des','jrk_des'),ref):pl[key]=v.reshape(3,1)
    pl.update(quat_des=np.array([[1.],[0.],[0.],[0.]]),omega_des=np.zeros((3,1)))
    qd={}
    for i in range(3):
        row=body(i+1)
        row.update(xi=q[i,:,None],xixiT=P[i],xidot=dq[i,:,None])
        qd[i]=row
    return pl,qd

@njit
def vectors(q,dq,P,attach,m,l,kx,kw,mu):
    values=np.empty((3,3))
    for i in range(3):
        x,y,z=q[i]
        H=np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
        w=np.cross(q[i],dq[i])
        a=attach[i]
        ml=m[i]*l[i]
        D=-ml*H@kx[i]@H
        b=ml*(w@w)*q[i]+m[i]*P[i]@a-m[i]*H@H@a-ml*H@kw[i]@w
        n=mu[i]/max(np.sqrt(mu[i]@mu[i]),1.e-9)
        values[i]=P[i]@mu[i]+D@n+b
    return values

class Model:
    @classmethod
    def from_feedback(cls,qd,attach,vehicles):
        self=cls()
        def gather(key):return np.array([qd[i][key].ravel() for i in range(3)])
        self.args=(gather('xi'),gather('xidot'),gather('xixiT').reshape(3,3,3),np.ascontiguousarray(attach.T),
                   *(np.array([getattr(u,k) for u in vehicles]) for k in ('mass','l','Kxi','Kw')))
        return self
    def vectors(self,mu):
        f=vectors(*self.args,np.ascontiguousarray(mu))
        if not np.isfinite(f).all():raise ValueError('合力非有限')
        return f
