"""Outer route governor for the frozen three-line D controller. No plant inputs."""
from collections import deque
from time import perf_counter
import csv
import numpy as np
from joint_flight import Flight

# Research settings. Each pair is a continuous ramp from inactive to full.
DEFAULT=dict(动力利用率=[.90,.945],张力极差牛=[40.,120.],位置米=[.13,.45],
             箱倾弧度=[.08,.28],附加力牛=[14.,89.],趋势周期=20,前推秒=.29,
             趋势限幅牛=30.,释放秒=2.,最大减速=.24)

class Governor:
    def __init__(self,cfg):
        self.cfg=cfg
        self.history=deque(maxlen=cfg['趋势周期']+1)
        self.risk=0.
        if not (0<cfg['最大减速']<1 and cfg['释放秒']>0 and cfg['趋势周期']>0):
            raise ValueError('调速参数错误')
        self.decay=np.exp(-.01/cfg['释放秒'])

    def step(self,usage,tension,valid,error,tilt,extra):
        c=self.cfg
        def ramp(x,key):
            lo,hi=c[key]
            return min(1.,max(0.,(x-lo)/(hi-lo)))
        if valid:
            T=np.asarray(tension,float)
            if T.shape!=(3,) or not np.isfinite(T).all():
                raise ValueError('有效张力数据错误')
            self.history.append(T.copy())
            h=c['趋势周期']
            if len(self.history)>h:
                change=(T-self.history[0])*(c['前推秒']/(h*.01))
                T=T+np.clip(change,-c['趋势限幅牛'],c['趋势限幅牛'])
            spread=float(np.ptp(T))
            line=ramp(spread,'张力极差牛')
        else:
            self.history.clear()
            spread=0.
            line=1.
        signals=(ramp(usage,'动力利用率'),line,ramp(error,'位置米'),
                 ramp(tilt,'箱倾弧度'),ramp(extra,'附加力牛'))
        self.risk=max(self.risk*self.decay,*signals)
        return 1.-c['最大减速']*self.risk,(spread,*signals,self.risk)

class Adaptive(Flight):
    version='裕度'
    def __init__(self,route,p,u,settings):
        super().__init__(route,p,u,settings)
        if self.group!='D' or self.governor or self.climb:
            raise ValueError('只能使用单一调速入口')
        self.speed_control=Governor(settings['在线进度'])
        self.speed_rows=[]

    def record(self,t,raw,moments,elapsed):
        start=perf_counter()
        super().record(t,raw,moments,elapsed)
        r=self.route
        o=self.obs
        use=self.rows[-1][22]
        fresh=o.status=='有效' and o.valid.all()
        force=float(np.linalg.norm(o.extra))
        # The current reference and request are immutable. This goal is an
        # input only to the next route.advance call, including at t=0.
        if t>=0.:
            self.goal,info=self.speed_control.step(use,o.tension,fresh,self.error,self.tilt,force)
        else:
            self.goal,info=1.,(0.,)*7
        self.rows[-1][25]=self.goal
        self.speed_rows.append([t,r.progress,r.rate,r.accel,r.jerk,self.goal,
            use,self.error,self.tilt,force,int(fresh),*info,*r.ref[2],*r.ref[3]])
        self.rows[-1][26]=elapsed+(perf_counter()-start)

    def save(self,path):
        super().save(path)
        with path.with_name('在线进度.csv').open('w',encoding='utf-8-sig',newline='') as file:
            w=csv.writer(file)
            w.writerow('任务秒 参考进度秒 进度速率 进度二阶导每秒 进度三阶导每平方秒 下帧目标速率 最大动力利用率 测量位置误差米 测量箱倾弧度 附加力估计模牛 有效测力 前推张力极差牛 动力风险 张力风险 位置风险 姿态风险 外扰风险 保持后风险 参考加速度X 参考加速度Y 参考加速度Z 参考加加速度X 参考加加速度Y 参考加加速度Z'.split())
            w.writerows(self.speed_rows)
