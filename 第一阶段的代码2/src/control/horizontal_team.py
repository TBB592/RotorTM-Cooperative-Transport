"""Isolated controller adapter. Reuses E15 measurement and geometric attitude code."""
import csv
import time
import numpy as np
import support_team
import horizontal_prediction as predictor


def options(mode):
    a=predictor.OPTIONS.copy()
    if mode=='joint':
        pass
    elif mode=='noPrediction':
        a[30]=a[37]=a[38]=a[39]=a[40]=0.
    elif mode=='noTension':
        a[31]=a[33]=0.
    elif mode=='neither':
        a[30]=a[37]=a[38]=a[39]=a[40]=a[31]=a[33]=0.
    elif mode=='noDamping':
        a[35]=a[36]=0.
    else:
        raise ValueError('未知消融方式')
    return a


class PreviewTeam(support_team.SupportTeam):
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        if len(self.opts)!=44 or self.mem.shape!=(55,3):
            raise RuntimeError('缺少本组观测器')
        self.predict=[]
        self.force_trace=[]

    def record(self,t,raw,moments,elapsed):
        start=time.perf_counter()
        self.force_trace.append([t,*self.mem[39,:2],*self.mem[40,:2],*self.mem[41,:2],
                                 *self.mem[42],*self.goal_force.ravel(),*self.mem[46:49,:2].ravel(),*self.mem[51,:2]])
        self.predict.append([t,*self.mem[31],self.mem[33,0],self.mem[9,0],
                             *self.mem[30,:2],*self.mem[32],self.goal])
        super().record(t,raw,moments,elapsed+time.perf_counter()-start)

    def save(self,path):
        super().save(path)
        with path.with_name('水平预测与绳力.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f)
            w.writerow(['任务时间秒']+[label+axis+'牛' for label in ('短时预测','合成补偿','共同绳力差') for axis in 'XY']+
                       [f'估计绳力误差模{i}牛' for i in (1,2,3)]+
                       [f'目标绳力{i}{a}牛' for i in (1,2,3) for a in 'XYZ']+
                       [f'预测绳力残差{i}{a}牛' for i in (1,2,3) for a in 'XY']+['未限速目标X牛','未限速目标Y牛'])
            w.writerows(self.force_trace)
        with path.with_name('支撑与机距预测.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f)
            w.writerow('秒,候选姿态支撑差额牛,预测水平机距米,速度缺口米每秒,质心垂速偏差米每秒,风险,空间残差X牛,空间残差Y牛,慢变外力X牛,慢变外力Y牛,慢变外力Z牛,调速目标'.split(','))
            w.writerows(self.predict)


def command(policy,feedback,mission,t,step,force_packet=None):
    result=support_team.command(policy,feedback,mission,t,step,force_packet)
    team=policy.preview
    team.goal_force=policy.last_mu
    team.goal=float(team.mem[9,1])
    return result
