"""Single-worker FIFO deadline model, for a fixed-rate offline experiment."""
import math
import numpy as np

class Deadline:
    def __init__(self,period=.01):
        if not math.isfinite(period) or period<=0:
            raise ValueError('周期无效')
        self.period=period
        self.debt=0.
        self.previous=None
        self.log=[]

    def dispatch(self,u,m,duration):
        if not math.isfinite(duration) or duration<0 or not (np.isfinite(u).all() and np.isfinite(m).all()):
            raise ValueError('无效请求或耗时')
        wait=self.debt
        self.debt=max(0.,wait+duration-self.period)
        late=self.debt>1.e-12
        if not late:
            self.previous=(u.copy(),m.copy(),len(self.log))
        if self.previous is None:
            raise RuntimeError('首次控制超期且没有有效历史指令')
        a,b,k=self.previous
        self.log.append((len(self.log),duration,wait,self.debt,int(late),k))
        return a.copy(),b.copy()
