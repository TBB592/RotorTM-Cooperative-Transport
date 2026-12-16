"""G only. Delay noisy Cartesian load-cell measurements alongside pose samples."""
from collections import deque
from dataclasses import dataclass
import numpy as np
from axial_cells import TensionPacket


@dataclass(frozen=True)
class CartesianPacket(TensionPacket):
    forces: np.ndarray

    def __post_init__(self):
        super().__post_init__()
        data=np.array(self.forces,dtype=float,copy=True)
        if data.shape!=(3,3):
            raise ValueError('三维测力代理数据维度错误')
        data.setflags(write=False)
        object.__setattr__(self,'forces',data)


class CartesianProxy:
    def __init__(self,settings):
        self.n=round(settings['时延_秒']/.01)
        if self.n<0 or abs(self.n*.01-settings['时延_秒'])>1e-8:
            raise ValueError('三维测力延迟应为非负周期整数倍')
        if settings['丢包率'] or any(settings['偏置_牛']) or settings['失效区间'] or settings.get('丢包区间'):
            raise ValueError('G 只用于健康三维传感器对照')
        self.history=deque()

    def push(self,packet,clock):
        self.history.append(packet)
        if len(self.history)>self.n:
            data=self.history.popleft()
            return CartesianPacket(data.timestamp,clock,np.linalg.norm(data.forces,axis=1),
                                   data.valid,data.forces)
