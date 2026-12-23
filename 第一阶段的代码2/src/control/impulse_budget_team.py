"""Isolated controller adapter. Reuses E15 measurement and geometric attitude code."""
import csv
import time
import numpy as np
import support_team
import impulse_budget


def options(mode):
    a=impulse_budget.OPTIONS.copy()
    if mode=='coupled':
        pass
    elif mode=='payload':
        a[23]=a[24]=0.
    elif mode=='noSpatial':
        a[18]=0.
    elif mode=='noSpacing':
        a[25]=0.
    elif mode=='constant':
        a[9]=a[24]=0.
    else:
        raise ValueError('未知消融方式')
    return a


class BudgetTeam(support_team.SupportTeam):
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        if len(self.opts)!=28 or self.mem.shape!=(34,3):
            raise RuntimeError('缺少本组观测器')
        self.predict=[]

    def record(self,t,raw,moments,elapsed):
        start=time.perf_counter()
        self.predict.append([t,*self.mem[31],self.mem[33,0],self.mem[9,0],
                             *self.mem[30,:2],*self.mem[32],self.goal])
        super().record(t,raw,moments,elapsed+time.perf_counter()-start)

    def save(self,path):
        super().save(path)
        with path.with_name('支撑与机距预测.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f)
            w.writerow('秒,候选姿态支撑差额牛,预测水平机距米,速度缺口米每秒,质心垂速偏差米每秒,风险,空间残差X牛,空间残差Y牛,慢变外力X牛,慢变外力Y牛,慢变外力Z牛,调速目标'.split(','))
            w.writerows(self.predict)


def command(policy,feedback,mission,t,step,force_packet=None):
    result=support_team.command(policy,feedback,mission,t,step,force_packet)
    team=policy.preview
    team.goal=float(team.mem[9,1])
    return result
