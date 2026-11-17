"""Analytic figure-eight reference and manual-start gate; no simulated states."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import threading
import numpy as np


class FigureEightMission:
    def __init__(self, amplitude_x=2.5, amplitude_y=2., speed=1., acceleration=.5,
                 jerk=.25, laps=2, hold=5.):
        vals = np.asarray([amplitude_x, amplitude_y, speed, acceleration, jerk, laps, hold], float)
        if not np.isfinite(vals).all() or min(vals[:6]) <= 0 or laps != int(laps) or hold < 0:
            raise ValueError('幅值、速度、加速度、jerk须为有限正数；圈数为正整数，保持时间非负')
        self.A, self.B, self.laps, self.hold = float(amplitude_x), float(amplitude_y), int(laps), float(hold)
        self.speed, self.acceleration, self.jerk = float(speed), float(acceleration), float(jerk)
        self.phase = 2*np.pi*self.laps
        # p(theta)=(A sin(theta), B sin(2 theta),0), theta=2*pi*n*S(t/T).
        # S=10u^3-15u^4+6u^5; max S'=15/8, max |S''|=10/sqrt(3), max |S'''|=60.
        c1, c2, c3 = [np.hypot(self.A, factor*self.B) for factor in [2, 4, 8]]
        d1, d2, d3 = self.phase*15/8, self.phase*10/np.sqrt(3), self.phase*60
        vb = c1*d1
        ab = c2*d1*d1+c1*d2
        jb = c3*d1**3+3*c2*d1*d2+c1*d3
        self.motion_duration = float(max(vb/speed, np.sqrt(ab/acceleration), np.cbrt(jb/jerk)))
        self.duration = self.motion_duration+self.hold
        self.bounds = [vb/self.motion_duration, ab/self.motion_duration**2, jb/self.motion_duration**3]

    def sample(self, t):
        if t <= 0 or t >= self.motion_duration:
            return tuple(np.zeros(3) for _ in range(4))
        T = self.motion_duration
        u = t/T
        theta = self.phase*(10*u**3-15*u**4+6*u**5)
        w = self.phase*(30*u*u-60*u**3+30*u**4)/T
        alpha = self.phase*(60*u-180*u*u+120*u**3)/T**2
        beta = self.phase*(60-360*u+360*u*u)/T**3
        p = np.array([self.A*np.sin(theta), self.B*np.sin(2*theta), 0.])
        p1 = np.array([self.A*np.cos(theta), 2*self.B*np.cos(2*theta), 0.])
        p2 = np.array([-self.A*np.sin(theta), -4*self.B*np.sin(2*theta), 0.])
        p3 = np.array([-self.A*np.cos(theta), -8*self.B*np.cos(2*theta), 0.])
        return p, p1*w, p2*w*w+p1*alpha, p3*w**3+3*p2*w*alpha+p1*beta

    def summary(self):
        samples = [self.sample(t) for t in np.linspace(0, self.motion_duration, 6001)]
        return {'类型': '八字绕行—返回起点—保持', 'X幅值_米': self.A, 'Y幅值_米': self.B,
                '完整八字圈数': self.laps, '请求峰值速度_米每秒': self.speed,
                '加速度限制_米每二次方秒': self.acceleration, 'jerk限制_米每三次方秒': self.jerk,
                '终点保持_秒': self.hold, '运动时间_秒': self.motion_duration, '总任务时间_秒': self.duration,
                '参考峰值速度_米每秒': float(max(np.linalg.norm(x[1]) for x in samples)),
                '参考峰值加速度_米每二次方秒': float(max(np.linalg.norm(x[2]) for x in samples)),
                '参考峰值jerk_米每三次方秒': float(max(np.linalg.norm(x[3]) for x in samples)),
                '解析保守上界_速度加速度jerk': self.bounds,
                '方法': '正弦八字与五次相位时间缩放；链式法则解析导数，按保守连续上界限速；不是论文原时序或最优规划',
                '注意': '上述限制仅约束参考，不直接约束实际无人机或载荷；空中悬停开始，无地面起飞'}


class HoldReference:
    def sample(self, t):
        return tuple(np.zeros(3) for _ in range(4))


class StartGate:
    def __init__(self):
        self.event = threading.Event()
        self.lock = threading.Lock()
        self.state = 'waiting'

    def request(self):
        with self.lock:
            if self.state != 'waiting':
                return False, '本次任务已开始或已完成；重新实验请关闭启动窗口并重新启动。'
            self.state = 'running'
            self.event.set()
            return True, '已开始当前配置的运输任务；实际运动与受力由RotorTM计算。'

    def finish(self):
        with self.lock:
            self.state = 'completed'
