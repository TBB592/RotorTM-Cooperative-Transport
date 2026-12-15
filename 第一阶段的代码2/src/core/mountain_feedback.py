"""Causal simulation of timestamped feedback for the MuJoCo mountain task."""
from collections import deque
from dataclasses import dataclass
from operator import index

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class MountainFeedbackPacket:
    time: float
    source_time: float
    imu_time: np.ndarray
    measured: np.ndarray
    feedback: np.ndarray


class MountainFeedback:
    """Sample world position/velocity and body attitude/rates on the control clock.

    Each row describes one body in the order payload, UAV 1, UAV 2, UAV 3:
    world position, world velocity, WXYZ quaternion, body angular rate.
    The first observation is held until the delayed queue has filled.
    """

    def __init__(self, condition='ideal', seed=0, dt=.01, delay=.04,
                 position_std=.005, velocity_std=.02, attitude_std_deg=0.,
                 angular_rate_std=0., separate_imu=False):
        if condition not in ('ideal', 'local_imu_delay', 'sensor_delay'):
            raise ValueError('无效的山地反馈模式')
        values = np.asarray([dt,delay,position_std,velocity_std,attitude_std_deg,
                             angular_rate_std], dtype=float)
        if not np.isfinite(values).all() or values[0] <= 0 or np.any(values[1:] < 0):
            raise ValueError('反馈周期必须有限且为正，延迟和标准差须有限且非负')
        self.condition = condition
        self.seed = index(seed)
        self.dt = float(values[0])
        self.delay = 0. if condition == 'ideal' else float(values[1])
        self.delay_steps = int(round(self.delay / self.dt))
        if not np.isclose(self.delay, self.delay_steps*self.dt, rtol=0., atol=1e-12):
            raise ValueError('模拟反馈时延须为控制周期的整数倍')
        self.position_std, self.velocity_std, self.attitude_std_deg, self.angular_rate_std = (
            map(float, values[2:]) if condition != 'ideal' else (0., 0., 0., 0.)
        )
        self.rng = np.random.default_rng(self.seed)
        # Preserve the position/velocity sequence in paired IMU stress tests.
        self.imu_rng = np.random.default_rng([self.seed, 1]) if separate_imu else self.rng
        self.history = deque(maxlen=self.delay_steps + 1)
        self.next_step = 0

    def configuration(self):
        return {
            '条件': self.condition, '随机种子': self.seed,
            '采样周期_秒': self.dt, '通信时延_秒': self.delay,
            '每轴世界位置标准差_米': self.position_std,
            '每轴世界速度标准差_米每秒': self.velocity_std,
            '每轴姿态旋转向量标准差_度': self.attitude_std_deg,
            '每轴机体角速度标准差_弧度每秒': self.angular_rate_std,
            '姿态噪声独立随机流': self.imu_rng is not self.rng,
            '本地姿态角速度及时反馈': self.condition == 'local_imu_delay',
            '边界': '仿真传感代理，独立白噪声；启动时仅保持第一个已采样值；无实机标定与融合。'
        }

    def sample(self, step, truth):
        step = index(step)
        if step != self.next_step:
            raise ValueError('反馈必须从第0周期开始按顺序采样，不能跳步或重复采样')
        truth = np.asarray(truth, dtype=float)
        if (truth.ndim != 2 or truth.shape[1:] != (13,) or len(truth) < 1
                or not np.isfinite(truth).all() or np.any(np.linalg.norm(truth[:,6:10],axis=1) < 1e-12)):
            raise ValueError('反馈真值须为有限的 N×13 状态及有效姿态')
        if self.history and truth.shape != self.history[-1][1].shape:
            raise ValueError('反馈对象数量不能在任务中途改变')
        measured = truth.copy()
        if self.position_std or self.velocity_std:
            noise = self.rng.standard_normal((len(truth), 2, 3))
            measured[:,:3] += noise[:,0]*self.position_std
            measured[:,3:6] += noise[:,1]*self.velocity_std
        if self.attitude_std_deg:
            delta = self.imu_rng.normal(0., np.deg2rad(self.attitude_std_deg), (len(truth),3))
            rotation = Rotation.from_quat(measured[:,[7,8,9,6]])
            measured[:,6:10] = (rotation*Rotation.from_rotvec(delta)).as_quat()[:,[3,0,1,2]]
        if self.angular_rate_std:
            measured[:,10:13] += self.imu_rng.normal(0., self.angular_rate_std, (len(truth),3))
        # Keep the queue independent of the telemetry packet.
        self.history.append((step, measured.copy()))
        source_step, delayed = self.history[0]
        current_time, source_time = step*self.dt, source_step*self.dt
        feedback = delayed.copy()
        imu_time = np.full(len(truth), source_time)
        if self.condition == 'local_imu_delay':
            feedback[1:,6:13] = measured[1:,6:13]
            imu_time[1:] = current_time
        for value in (imu_time, measured, feedback):
            value.setflags(write=False)
        self.next_step += 1
        return MountainFeedbackPacket(current_time, source_time, imu_time, measured, feedback)
