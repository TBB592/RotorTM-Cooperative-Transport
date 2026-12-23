"""Measurement-side adapter for centroid and relative geometry prediction."""
import csv
import time
import support_team
from horizontal_team import command
from horizon_team import HorizonTeam, options as prior

# [CM position, shape, mount prediction, CM rate, shape rate, blend, parallel, fast]
EXTRA=[0.12, 0.3, 1.0, 0.12, 0.05, 0.9, 0.4, 0.5, 0.75, 4.5, 2.0, 0.98, 1.0, 0.0]


def options(mode):
    p=prior('joint')+EXTRA
    if mode=='joint':
        return p
    if mode=='noCentroid':
        p[57]=0.
    elif mode=='noGuard':
        p[69]=p[70]=0.
    elif mode=='noShape':
        p[58]=0.
    elif mode=='noMount':
        p[59]=0.
    elif mode=='baseline':
        p[62]=0.
    else:
        raise ValueError('未知试验模式')
    return p


class CentroidTeam(HorizonTeam):
    def __init__(self,route,p,u,settings):
        support_team.SupportTeam.__init__(self,route,p,u,settings)
        if len(self.opts)!=71 or self.mem.shape!=(74,3):
            raise ValueError('需要 E19 参数及状态')
        self.predict=[]
        self.force_trace=[]
        self.plan_log=[]
        self.shape_log=[]

    def record(self,t,raw,moments,elapsed):
        start=time.perf_counter()
        m=self.mem
        self.shape_log.append([t,int(m[62,0]>0 and self.opts[62]>0),*m[64:73,:2].ravel(),*m[73]])
        super().record(t,raw,moments,elapsed+time.perf_counter()-start)

    def save(self,path):
        super().save(path)
        with path.with_name('质心与相对几何.csv').open('w',encoding='utf-8-sig',newline='') as f:
            writer=csv.writer(f)
            keys=('质心误差米','相对位移米','目标相对位移米','候选终点质心误差米','候选终点相对位移米',
                  '质心灵敏度米每牛','相对位移灵敏度米每牛','未约束解牛','原支撑方案牛')
            writer.writerow(['任务秒','预测有效']+[key+axis for key in keys for axis in 'XY']+['保护权重','前推角度近似度','混合系数'])
            writer.writerows(self.shape_log)
