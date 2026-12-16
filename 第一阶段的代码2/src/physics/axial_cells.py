"""Three independent scalar load cells. Simulation truth never crosses the bus."""
from dataclasses import dataclass
from collections import deque
import numpy as np


@dataclass(frozen=True)
class TensionPacket:
    source_time: float
    received_time: float
    tension: np.ndarray
    valid: np.ndarray

    def __post_init__(self):
        if not 0 <= self.source_time <= self.received_time:
            raise ValueError("测力时钟错误")
        for name, dtype in (("tension",float),("valid",bool)):
            a=np.array(getattr(self,name),dtype,copy=True)
            if a.shape!=(3,):
                raise ValueError("三绳标量接口只接受三个数")
            a.setflags(write=False)
            object.__setattr__(self,name,a)


@dataclass(frozen=True)
class DiagnosedPacket(TensionPacket):
    # Channel health only. No true magnitude, direction or future fault schedule.
    reasons: tuple


class AxialCells:
    def __init__(self, settings, seed):
        self.noise=float(settings['噪声_牛'])
        self.bias=np.asarray(settings['偏置_牛'],float)
        self.loss=float(settings['丢包率'])
        self.fail=settings['失效区间']
        self.bursts=settings.get('丢包区间',[])
        for channel,start,end in self.fail+self.bursts:
            if channel not in (1,2,3) or not 0<=start<end<np.inf:
                raise ValueError('测力事件须为 1..3 号绳及有效物理时间区间')
        delay=float(settings['时延_秒'])
        self.n=round(delay/.01)
        if (not 0<=self.loss<=1 or not 0<=self.noise<np.inf or self.bias.shape!=(3,)
                or not np.isfinite(self.bias).all() or self.n<0 or abs(self.n*.01-delay)>1e-8):
            raise ValueError('测力参数无效')
        self.queue=deque()
        self.rng=np.random.default_rng(seed+310000)

    def sample(self, clock, force, direction, taut):
        axial=np.sum(force*direction,axis=1)
        y=axial+self.bias+self.rng.normal(0,self.noise,3)
        valid=np.asarray(taut,bool)&(axial>.5)&(y>.5)&(y<=1000)
        reason=np.where(valid,'正常','无载或超量程').astype('U10')
        reason[self.rng.random(3)<self.loss]='丢包'
        for events,label in ((self.bursts,'丢包'),(self.fail,'通道失效')):
            for channel,start,end in events:
                if start<=clock<end:
                    reason[channel-1]=label
        valid=reason=='正常'
        self.queue.append((clock,np.where(valid,y,np.nan),valid,tuple(reason)))
        if len(self.queue)>self.n:
            stamp,values,ok,reasons=self.queue.popleft()
            return DiagnosedPacket(stamp,clock,values,ok,reasons)

    def from_plant(self, clock, plant, cells, p):
        from rotor_tm_utils import utilslib
        x=plant.state.reshape(4,13)
        delta=x[1:,:3]-x[0,:3]-(utilslib.QuatToRot(x[0,6:10])@p.rho_vec_list).T
        direction=delta/np.linalg.norm(delta,axis=1)[:,None]
        return self.sample(clock,cells.truth,direction,~np.asarray(plant.model.cable_is_slack,bool).reshape(3))
