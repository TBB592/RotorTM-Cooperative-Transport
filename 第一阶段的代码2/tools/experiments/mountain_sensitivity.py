"""Prespecified simulation sensitivities, separate from the controller estimates.

These perturbations are deliberately illustrative, not hardware calibration.
The existing mission, thrust budget, nominal vehicle model and acceptance
limits are invariant. Named stresses share the same gust for each seed.
"""
from copy import copy
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class Stress:
    new_wind: bool = False
    mass_scale: float = 1.
    cable_delta: float = 0.
    load_cell: bool = False
    slow: bool = False
    imu: bool = False

    def plant(self, nominal):
        # Homogeneous payload with unchanged dimensions and mass distribution.
        actual = copy(nominal)
        actual.mass = self.mass_scale * nominal.mass
        actual.I = self.mass_scale * nominal.I
        actual.cable_length = np.array(nominal.cable_length, dtype=float, copy=True)
        actual.cable_length[0] += self.cable_delta
        return actual

    def configure(self, route, sensors, seed):
        """Update only run-local config dictionaries, never the saved defaults."""
        if self.new_wind:
            route['廊道扰动']['随机阵风']['种子'] = seed + 3000
        if self.slow:
            sensors['通信时延_秒'] = .06
            sensors['执行器']['时间常数_秒'] = .06
        if self.imu:
            sensors['姿态标准差_度'] = .1
            sensors['角速度标准差_弧度每秒'] = .01

    def sense(self, tension, rng):
        if not self.load_cell:
            return tension
        return np.maximum(0., tension*1.03 + rng.normal(0., .5, size=tension.shape))

    def snapshot(self, nominal, actual, nominal_tau):
        def describe(p):
            return {'质量_千克': p.mass, '惯量_千克平方米': np.asarray(p.I).tolist(),
                    '绳长_米': np.asarray(p.cable_length).tolist()}
        return {'真实仿真对象': describe(actual), '控制器名义对象': describe(nominal),
                '控制器执行器时间常数_秒': nominal_tau,
                '绳力比例偏差': .03 if self.load_cell else 0.,
                '绳力白噪声标准差_牛': .5 if self.load_cell else 0.,
                '适用范围': '参数仅作仿真敏感性对照，未经硬件标定。'}


CASES = {
    'nominal': Stress(),
    'wind': Stress(new_wind=True),
    'mass': Stress(new_wind=True, mass_scale=1.05),
    'cable': Stress(new_wind=True, cable_delta=.05),
    'load_cell': Stress(new_wind=True, load_cell=True),
    'slow': Stress(new_wind=True, slow=True),
    'imu': Stress(new_wind=True, imu=True),
    'combined': Stress(new_wind=True, mass_scale=1.05, cable_delta=.05,
                       load_cell=True, slow=True, imu=True),
}
