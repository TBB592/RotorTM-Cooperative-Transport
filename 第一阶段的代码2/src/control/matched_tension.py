"""E13. Align torque residuals with the angular momentum slope kernel."""
import numpy as np
from scipy.spatial.transform import Rotation
from window_tension import WindowObserver,DT,norm


class MatchedObserver(WindowObserver):
    def __init__(self,p,settings):
        super().__init__(p,settings)
        # Integrate the slope weights over each interval, then trapezoid-average
        # its endpoint torques. Sum of the resulting weights is one.
        w=DT*np.cumsum(self.kernel_h[::-1])[:-1][::-1]
        self.weights_m=np.convolve(w,[.5,.5])
        self.samples={}

    def observe(self,clock,stamp,state,packet):
        if packet is not None and packet.received_time<=clock:
            k=round(packet.source_time/DT)
            if abs(k*DT-packet.source_time)<1.e-8:
                self.samples[k]=np.where(packet.valid,packet.tension,np.nan)
        while self.samples and next(iter(self.samples))*DT<clock-.15-len(self.kernel_h)*DT:
            self.samples.pop(next(iter(self.samples)))
        super().observe(clock,stamp,state,packet)

    def estimate(self,key,packet,i):
        keys=range(key-len(self.kernel_h)+1,key+1)
        if any(k not in self.buffer or k not in self.samples for k in keys):
            return np.nan,np.nan
        x=np.stack([self.buffer[k] for k in keys])
        other=np.arange(3)!=i
        healthy=np.stack([self.samples[k][other] for k in keys])
        quat=x[:,0,[7,8,9,6]]
        if (not np.all(np.isfinite(healthy)&(healthy>.5)) or not np.all(norm(quat,axis=1)>1.e-8)
                or not np.isfinite(x).all()):
            return np.nan,np.nan
        R=Rotation.from_quat(quat).as_matrix()
        H=np.einsum('nij,nj->ni',R,x[:,0,10:13]@self.I.T)
        arms=self.rho@R.transpose(0,2,1)
        delta=x[:,1:,:3]-x[:,0:1,:3]-arms
        lengths=norm(delta,axis=2,keepdims=True)
        if not np.all(lengths>1.e-6):return np.nan,np.nan
        a=np.cross(arms,delta/lengths)
        known=np.einsum('ni,nij->nj',healthy,a[:,other])
        line=a[:,i]
        d=np.sum(line*line,axis=1)
        mean_arm=self.weights_m@line
        den=mean_arm@mean_arm
        if min(d)<.25 or den<.25:return np.nan,np.nan
        # Instantaneous quasi-static support changes with the two intact lines.
        # Fit one common dynamic offset, never an old reading of the failed line.
        support=-np.sum(line*known,axis=1)/d
        rem=self.kernel_h@H-self.weights_m@(known+support[:,None]*line)
        offset=(mean_arm@rem)/den
        residual=norm(rem-offset*mean_arm)
        value=support[-1]+offset
        return (value if 10.<value<1000. and residual<=self.threshold else np.nan),residual
