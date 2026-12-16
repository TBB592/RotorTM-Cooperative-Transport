"""Screening only. Correct the measured horizontal closing velocity before the original attitude controller."""
import numpy as np
from reserve_tracking import ReserveTracking


class Spacing(ReserveTracking):
    def feedback(self,team,pl,qd,original):
        gain,look,keep,cap=self.cfg['相对运动']
        pos=np.array([qd[i]['pos'].ravel()[:2] for i in range(3)])
        vel=np.array([qd[i]['vel'].ravel()[:2] for i in range(3)])
        correction=np.zeros_like(original)
        for i,j in [(0,1),(1,2),(2,0)]:
            n=pos[i]-pos[j]
            gap=np.linalg.norm(n)
            n/=max(gap,1e-7)
            closing=max(0.,n@(vel[j]-vel[i]))
            delta=n*min(cap,gain*max(0.,keep+look*closing-gap))
            correction[i,:2]+=delta
            correction[j,:2]-=delta
        return super().feedback(team,pl,qd,original+correction)


from blind_transport import Team


class InternalTeam(Team):
    def mu(self,t):
        # Paired internal forces across the suspension triangle. Use only
        # lagged measured residuals. Freeze original static hover state.
        gain,threshold=self.tracker.cfg['内力']
        direction=self.steer[:2]
        size=np.linalg.norm(direction)
        unit=direction/max(size,1e-9)
        v=self.rho[:,:2]-self.rho[:,:2].mean(axis=0)
        internal=(v@unit)[:,None]*unit*gain*max(0.,size-threshold)
        old=self.static
        self.static=old.copy()
        self.static[:,:2]+=internal
        try:
            return super().mu(t)
        finally:
            self.static=old
