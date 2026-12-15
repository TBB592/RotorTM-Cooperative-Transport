"""Plan cable directions from a known reference, without access to plant state.

Use the tension-to-wrench map for a level payload, following the virtual
force construction in Lee (2014, arXiv:1403.3684). Static internal tension
comes from the project's spread formation. This is feedforward only.
"""
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d

from constrained_allocation import wrench_matrix


def cable_forces(rho, static, mass, acceleration):
    """Minimum-norm increment for translational acceleration and zero torque."""
    matrix = wrench_matrix(np.eye(3), rho)
    if np.linalg.matrix_rank(matrix) < 6:
        raise ValueError('吊点不能产生完整六维合力和力矩')
    delta = mass * np.asarray(acceleration) @ np.linalg.pinv(matrix)[:, :3].T
    forces = static + delta.reshape(-1, rho.shape[1], 3)
    if not np.isfinite(forces).all() or np.any(forces[:, :, 2] <= 0):
        raise ValueError('参考加速度未得到向上的有效绳力')
    return forces


class WrenchFormation:
    """Smooth only the relative formation; keep the original mission clock."""
    def __init__(self, mission, payload, static, tau, sample_period=.05):
        if not np.isfinite([tau, sample_period]).all() or min(tau, sample_period) <= 0:
            raise ValueError('规划采样间隔和执行器时间常数须为正')
        # Low-frequency group delay of the matched attitude loop (three
        # coincident poles at -1/(3*tau)). The entire route is known offline.
        self.sigma = 9.*tau
        self.duration = mission.duration
        self.rho = payload.rho_vec_list
        self.lengths = np.asarray(payload.cable_length)[:, None]
        times = np.linspace(0., mission.duration, int(np.ceil(mission.duration/sample_period))+1)
        a = np.array([mission.sample(t)[2] for t in times])
        filtered = gaussian_filter1d(a, self.sigma/times[1], axis=0, mode='constant')
        # Bring the offset, velocity and acceleration back to hover at the endpoints.
        u = np.minimum(1., np.minimum(times, times[-1]-times)/(3.*self.sigma))
        filtered *= (u**3*(10.-15.*u+6.*u**2))[:, None]
        forces = cable_forces(self.rho, static, payload.mass, filtered)
        self.spline = CubicSpline(times, forces, bc_type='clamped', extrapolate=False)

    def sample(self, mission, local):
        t = np.clip(local, 0., self.duration)
        center, velocity, acceleration, _ = mission.sample(t)
        f = self.spline(t)
        df = self.spline(t, 1)
        ddf = self.spline(t, 2)
        if t == 0. or t == self.duration:
            df = ddf = np.zeros_like(f)
        tension = np.linalg.norm(f, axis=1, keepdims=True)
        direction = f/tension
        speed = np.sum(df*direction, axis=1, keepdims=True)
        rate = (df-speed*direction)/tension
        curvature = np.sum(ddf*direction+df*rate, axis=1, keepdims=True)
        second = (ddf-curvature*direction-2.*speed*rate)/tension
        return (center+self.rho.T+self.lengths*direction, velocity+self.lengths*rate,
                acceleration+self.lengths*second, tension[:, 0])

    def command_sample(self, mission, local, masses, delay=None, preview=False):
        """Return references for feedback plus a separate acceleration feedforward.

        Measurement position/velocity track the reference at the source time.
        Only the horizontal force anticipates the matched attitude response.
        No delayed or future plant data are read by this planner.
        """
        target, velocity, acceleration, tension = self.sample(mission, local)
        if delay is not None:
            target, velocity, _, _ = self.sample(mission, local-delay)
        if preview:
            future = min(local+self.sigma, self.duration)
            _, _, lead, _ = self.sample(mission, future)
            delta = (self.spline(future)-self.spline(local))/masses[:, None]
            acceleration[:, :2] = lead[:, :2]+delta[:, :2]
        return target, velocity, acceleration, tension
