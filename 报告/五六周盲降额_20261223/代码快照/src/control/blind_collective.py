"""Measured collective impulse + cable closed loop. No wind, motor index or plant input."""
from pathlib import Path
from collections import deque
import numpy as np
from cable_damping import tension_map
from plan_box import solve_three
import blind_lateral

FILES=blind_lateral.FILES+[Path(blind_lateral.__file__)]
MODES={'支撑恢复':(.55,1.,0.),'整体动量':(.55,1.,1.),'部分动量':(.55,.6,.5),
       '宽支撑':(.95,1.,0.),'宽动量':(.95,1.,1.),'宽部分':(.95,.6,.5)}

def correction(history,total,gravity):
    # Trapezoidal integration over the preceding 200 ms.
    dv=history[-1][0]-history[0][0]
    mean=np.mean([a[1] for a in history],axis=0)
    mean+=(mean-.5*(history[-1][1]+history[0][1]))/(len(history)-1)
    return dv/((len(history)-1)*.01)+[0.,0.,total*gravity]-mean

def choose(name):
    preload,wz,wh=MODES[name]
    class Team(blind_lateral.choose('侧向')):
        def __init__(self,route,p,u,settings):
            super().__init__(route,p,u,settings)
            self.preload=preload
            self.hist=deque(maxlen=21)
            self.motor=np.full(3,self.total*self.tracker.g/3.)
            self.air=np.zeros(3)
            self.gate=0.
        def recover(self,team,pl,qd,original):
            tr=self.tracker
            momentum=self.mass*pl['vel'].ravel()+sum(tr.m[i,0]*qd[i]['vel'].ravel() for i in range(3))
            net=sum(self.motor[i]*qd[i]['rot'][:,2] for i in range(3))
            self.hist.append((momentum,net))
            if self.obs.status=='有效' and len(self.hist)==21:
                estimate=correction(self.hist,self.total,tr.g)
                self.air+=.08*(estimate-self.air)
                self.gate=np.clip((np.linalg.norm(self.obs.extra)-4.)/25.,0.,1.)
                # Only the non-payload part of horizontal residual is missing
                # in the force balance used by the cable observer.
                aero=self.air[:2]-self.obs.raw[:2]
                original=original.copy()
                original[:,:2]-=wh*self.gate*np.clip(aero,-100.,100.)/3.
            else:
                self.air[:]=0.
                self.gate=0.
            return super().recover(team,pl,qd,original)

        def allocate(self,base):
            f=super().allocate(base)
            tr=self.tracker
            if self.gate>0:
                pl=tr.payload
                e=pl['pos_des'][2,0]-pl['pos'][2,0]
                v=pl['vel_des'][2,0]-pl['vel'][2,0]
                z=tr.body[:,2]
                goal=self.total*(tr.g+self.route.ref[2][2]+1.6*e+1.2*v)-self.air[2]
                need=wz*self.gate*np.clip(goal-z@f,0.,180.)
                if need>0:
                    inv=tr.rot@tr.inv@tr.rot.T
                    J,M=tension_map(tr.q,tr.body,tr.axes@tr.rot.T,tr.mass,inv,tr.m.ravel())
                    G=inv@M.T@J
                    A=np.vstack((np.eye(3),self.total*1.4*G[:2],np.sqrt(tr.support)*z))
                    y=A@f
                    y[-1]+=np.sqrt(tr.support)*need
                    alt,_=solve_three(A,y,f,self.cap)
                    dt=J@(alt-base)
                    if np.all(self.obs.tension+dt>=.5*(self.obs.tension+.5)-1e-7):
                        row=tr.allocation[-1]
                        request=np.asarray(row[1:4])
                        row[4:]=[*alt,*(alt-request),z@(alt-request)]
                        tr.previous+=alt-f
                        tr.rows[-1][6:15]=[*(alt-base),*dt,*(self.limits-alt)]
                        self.journal[-1][6]=z@(alt-base)
                        self.journal[-1][10:13]=alt.tolist()
                        f=alt
            self.motor+=np.clip(-np.expm1(-.01/.05)*(f-self.motor),-30.,30.)
            return f
    return Team
