"""Experimental D allocator. No wind map, truth, future packets or governor."""
import csv
import numpy as np
from equilibrium import EquilibriumTeam,feasible_gain
from blind_transport import DT,limit,norm


def useful_shift(lag,deficit,noise):
    """Bounded LS projection, correcting only the uncompensated horizontal lag."""
    l=np.array([lag[0],lag[1],0.],float)
    length=norm(l)
    if not np.isfinite(length) or not np.isfinite(deficit).all() or noise<0:
        raise ValueError('invalid force residual')
    if length<=noise:return np.zeros(3)
    return l*np.clip(((l@deficit)/length-noise)/length,0.,1.)


class LagTeam(EquilibriumTeam):
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        if self.group!='D' or self.obs.cartesian or not self.filter_time:
            raise ValueError('requires filtered fixed-pace scalar D')
        self.shift=np.zeros(3)
        self.lag_rows=[]

    def mu(self,t):
        o=self.obs
        old=self.static
        fresh=o.status=='有效' and o.valid.all()
        proposed=np.zeros(3)
        missing=np.zeros(3)
        if fresh:
            gain=self.tracker.cfg['前馈']
            # At the delayed measurement time, estimate required horizontal cable
            # force from the nominal trajectory and current causal disturbance.
            r=self.route
            age=max(0.,o.received-o.source)
            ref=self.nominal(max(0.,r.progress-age))
            missing=ref-o.extra-o.tension@o.direction
            proposed=useful_shift(gain*(self.steer-o.extra),missing,3*np.sqrt(3)*.5)
        # Release on invalid data. No reuse of the last measurement.
        # Filter over the existing impulse window and cap total shift slew.
        dtau=-np.expm1(-1./o.n)
        self.shift+=limit(dtau*(proposed-self.shift),3*.86*self.step_limit)
        du=(self.P@self.shift).reshape(3,3)
        acc=self.route.ref[2]
        nominal=old+(self.P@(self.mass*acc-self.steer*self.tracker.cfg['前馈'])).reshape(3,3)
        nominal+=self.tracker.m*(acc+[0,0,self.tracker.g])
        scale=min(1.,feasible_gain(nominal,du,self.cap))
        self.shift*=scale
        self.static=old+scale*du
        try:
            value=super().mu(t)
        finally:
            self.static=old
        self.lag_rows.append([t,int(fresh),*missing[:2],*proposed[:2],*self.shift[:2],scale])
        return value

    def save(self,path):
        super().save(path)
        with path.with_name('合力缺口反馈.csv').open('w',newline='',encoding='utf-8-sig') as f:
            w=csv.writer(f)
            w.writerow(['控制秒','三绳同步有效','缺口X牛','缺口Y牛','投影X牛','投影Y牛','修正X牛','修正Y牛','动力缩放'])
            w.writerows(self.lag_rows)
