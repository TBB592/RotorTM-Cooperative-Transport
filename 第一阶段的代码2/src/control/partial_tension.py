"""Two healthy load cells and payload angular impulse. No wind input."""
from collections import deque
import csv
import numpy as np
from scipy.spatial.transform import Rotation
from axial_cells import DiagnosedPacket
from blind_transport import Observer,DT,norm
from equilibrium import EquilibriumTeam


def reconstruct(q,arms,torque,tension,i,threshold):
    """Use the component of the moment balance in the missing line's direction."""
    a=np.cross(arms,q)
    other=np.arange(3)!=i
    rem=torque-tension[other]@a[other]
    d=a[i]@a[i]
    if not np.isfinite(rem).all() or not d>=.25:
        return np.nan,np.nan
    value=(a[i]@rem)/d
    residual=norm(rem-value*a[i])
    return (value if 10.<value<1000. and residual<=threshold else np.nan),residual


class PartialObserver(Observer):
    def __init__(self,p,settings):
        super().__init__(p,settings['观测窗_秒'])
        self.regression=bool(settings.get('冲量回归外推',False))
        self.predict=bool(settings.get('启用时延外推',True))
        self.I=p.I.copy()
        self.buffer={}
        self.threshold=settings['单绳容错']['正交残差上限_牛米']
        self.entries=[]
        self.recovered=deque(maxlen=self.n+1)
        self.streak=0
        self.previous_missing=-1

    def observe(self,clock,stamp,state,packet):
        # Keep the angular impulse and measured geometry at the same source time.
        if 0<=stamp<=clock and abs(stamp-round(stamp/DT)*DT)<1.e-8:
            self.buffer[round(stamp/DT)]=state.reshape(4,13).copy()
        for k in list(self.buffer):
            if clock-k*DT>.17:
                del self.buffer[k]
        idx=-1
        estimate=residual=np.nan
        if packet is not None and packet.received_time<=clock and packet.valid.sum()==2:
            i=int(np.argmin(packet.valid))
            key=round(packet.source_time/DT)
            if (key in self.buffer and key-1 in self.buffer and stamp>=packet.source_time
                    and abs(packet.source_time-key*DT)<1.e-8 and abs(packet.source_time-self.previous-DT)<1.e-7
                    and getattr(packet,'reasons',('','',''))[i] in ('通道失效','丢包')):
                prev,x=self.buffer[key-1],self.buffer[key]
                rotations=Rotation.from_quat(np.stack([y[0,[7,8,9,6]] for y in (prev,x)])).as_matrix()
                H=[R@self.I@y[0,10:13] for R,y in zip(rotations,(prev,x))]
                torque=(H[1]-H[0])/DT
                arms=self.rho@rotations[1].T
                diff=x[1:,:3]-x[0,:3]-arms
                q=diff/np.maximum(1.e-8,norm(diff,axis=1,keepdims=True))
                estimate,residual=reconstruct(q,arms,torque,packet.tension,i,self.threshold)
                if np.isfinite(estimate):
                    idx=i
                    v=packet.tension.copy()
                    v[i]=estimate
                    packet=DiagnosedPacket(packet.source_time,packet.received_time,v,np.ones(3,bool),packet.reasons)
        super().observe(clock,stamp,state,packet)
        if idx>=0 and self.source==packet.source_time:
            # Keep the outage visible. The failed channel cannot update direct trim.
            self.valid[idx]=False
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


class PartialTeam(EquilibriumTeam):
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        self.obs=PartialObserver(p,settings)

    def record(self,t,raw,moments,elapsed):
        super().record(t,raw,moments,elapsed)
        o=self.obs
        if o.previous_missing>=0:
            self.rows[-1][3+o.previous_missing]=0.
        if o.partial:
            self.rows[-1][9]='角冲量辅助'

    def save(self,path):
        super().save(path)
        with path.with_name('单绳重建.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f)
            w.writerow(['物理时间_秒','采样时间_秒','重建绳号_零为未使用','估计拉力_牛','正交残差_牛米','辅助窗口','测量1有效','测量2有效','测量3有效'])
            w.writerows(self.obs.entries)
