"""E12. Project a causal angular momentum trend onto the missing moment arm."""
import numpy as np
from scipy.spatial.transform import Rotation
from axial_cells import DiagnosedPacket
from blind_transport import Observer, DT, norm
from partial_tension import PartialObserver, reconstruct


class WindowObserver(PartialObserver):
    def __init__(self,p,settings):
        super().__init__(p,settings)
        count=settings['单绳容错']['角动量样本数']
        if not isinstance(count,int) or not 3<=count<=41:
            raise ValueError('角动量样本数超界')
        t=(np.arange(count)-(count-1)/2)*DT
        self.kernel_h=t/(t@t)

    def estimate(self,key,packet,i):
        """Fit H(t) over a gap-free window ending exactly at the source sample."""
        keys=range(key-len(self.kernel_h)+1,key+1)
        if any(k not in self.buffer for k in keys):
            return np.nan,np.nan
        x=self.buffer[key]
        history=np.array([self.buffer[k][0,6:13] for k in keys])
        if not np.isfinite(history).all() or np.any(norm(history[:,:4],axis=1)<1.e-8):
            return np.nan,np.nan
        rotations=Rotation.from_quat(history[:,[1,2,3,0]]).as_matrix()
        H=np.einsum('nij,nj->ni',rotations,history[:,4:]@self.I.T)
        torque=self.kernel_h@H
        arms=self.rho@rotations[-1].T
        diff=x[1:,:3]-x[0,:3]-arms
        lengths=norm(diff,axis=1,keepdims=True)
        if not np.all(lengths>1.e-6) or not np.all(packet.tension[packet.valid]>.5):
            return np.nan,np.nan
        return reconstruct(diff/lengths,arms,torque,packet.tension,i,self.threshold)

    def observe(self,clock,stamp,state,packet):
        if 0<=stamp<=clock and abs(stamp-round(stamp/DT)*DT)<1.e-8:
            self.buffer[round(stamp/DT)]=state.reshape(4,13).copy()
        for k in list(self.buffer):
            if clock-k*DT>.15+len(self.kernel_h)*DT:
                del self.buffer[k]
        idx=-1
        estimate=residual=np.nan
        if (packet is not None and 0<=packet.source_time<=packet.received_time<=clock
                and clock-packet.source_time<=.15+1.e-9 and packet.valid.sum()==2
                and stamp>=packet.source_time and abs(packet.source_time-self.previous-DT)<1.e-7):
            i=int(np.argmin(packet.valid))
            key=round(packet.source_time/DT)
            if (abs(packet.source_time-key*DT)<1.e-8 and
                    getattr(packet,'reasons',('','',''))[i] in ('通道失效','丢包')):
                estimate,residual=self.estimate(key,packet,i)
                if np.isfinite(estimate):
                    idx=i
                    v=packet.tension.copy()
                    v[i]=estimate
                    packet=DiagnosedPacket(packet.source_time,packet.received_time,v,np.ones(3,bool),packet.reasons)
        # Only the impulse estimator may consume a reconstruction. Never run
        # the one-step fallback on rejected packets or enable direct trim.
        Observer.observe(self,clock,stamp,state,packet)
        if idx>=0 and self.source==packet.source_time:
            self.valid[idx]=False
            self.reasons=packet.reasons
            self.difference[idx]=0.
            self.streak+=1
            self.gap=self.streak
        else:
            self.streak=0
            idx=-1
        if self.previous_missing>=0:
            self.difference[self.previous_missing]=0.
        self.previous_missing=idx
        self.recovered.append(idx>=0)
        self.partial=bool(any(self.recovered) and self.status=='有效')
        self.entries.append([clock,self.source,idx+1,estimate,residual,int(self.partial),*self.valid.astype(int)])
