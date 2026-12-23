"""E18 adapter. The controller receives no seed, degradation index or wind."""
import csv
import time
import support_team
from horizontal_team import PreviewTeam, command
from impulse_support import OPTIONS


def options(mode):
    p=OPTIONS.copy()+[0.8,15,0.5,0.6,0.00055,0.85,0.15,1.6,0.15,0,0.55,0.4,0.22]
    if mode=='joint':
        return p
    if mode=='noPlan':
        p[44]=p[55]=p[56]=0.
    elif mode=='noReserve':
        p[50]=p[53]=p[54]=0.
    elif mode=='noPulse':
        p[55]=p[56]=0.
    elif mode=='baseline':
        p[44]=p[50]=p[53]=p[54]=p[55]=p[56]=0.
    else:
        raise ValueError('未知试验组')
    return p


class HorizonTeam(PreviewTeam):
    def __init__(self,route,p,u,settings):
        support_team.SupportTeam.__init__(self,route,p,u,settings)
        if len(self.opts)!=57 or self.mem.shape!=(64,3):
            raise RuntimeError('需要 E18 参数和状态')
        self.predict=[]
        self.force_trace=[]
        self.plan_log=[]

    def record(self,t,raw,moments,elapsed):
        start=time.perf_counter()
        m=self.mem
        self.plan_log.append([t,m[62,0],m[55,0],*m[56],*m[57,:2],*m[58],
                              *m[59,:2],*m[63,:2],*m[3:6,:2].ravel()])
        super().record(t,raw,moments,elapsed+time.perf_counter()-start)

    def save(self,path):
        super().save(path)
        with path.with_name('冲量与支撑分配.csv').open('w',encoding='utf-8-sig',newline='') as f:
            writer=csv.writer(f)
            writer.writerow('任务秒,额外扰动权重,质心垂速误差米每秒,扣除差动支撑余量牛,软半径牛,预测高度偏差米,预测X牛,预测Y牛,合成X牛,合成Y牛,软投影量牛,原先X牛,原先Y牛,快速差X牛,快速差Y牛,姿态力1X牛,姿态力1Y牛,姿态力2X牛,姿态力2Y牛,姿态力3X牛,姿态力3Y牛'.split(','))
            writer.writerows(self.plan_log)
