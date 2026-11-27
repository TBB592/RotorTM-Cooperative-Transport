"""Place a fixed spatial wind exit from a checked nominal 3D flight path."""
import math
import numpy as np

SAMPLE_PERIOD = .05

def configure_wind_course(config, mission):
    wind = config.get('廊道扰动', {})
    if '参考穿越距离_米' not in wind:
        return
    distance = float(wind['参考穿越距离_米'])
    region = np.asarray(wind['区域_米'], dtype=float).copy()
    duration = float(mission.motion_duration)
    if (region.shape != (2, 3) or not np.isfinite(region).all()
            or np.any(region[0] >= region[1])
            or not math.isfinite(duration) or duration <= 0
            or not math.isfinite(distance) or distance <= 0):
        raise ValueError('风廊区域、参考距离和任务时长须有效')
    lower, upper = region
    centerline = np.asarray([mission.sample(t)[0] for t in
         np.linspace(0., duration, math.ceil(duration/SAMPLE_PERIOD)+1)])
    if centerline.shape[1:] != (3,) or not np.isfinite(centerline).all():
        raise ValueError('风廊参考点须为有限三维位置')
    x = centerline[:,0]
    crossings = np.flatnonzero((x[:-1] < lower[0]) & (x[1:] >= lower[0]))
    if not len(crossings):
        raise ValueError('参考航线没有向前穿过风廊入口')
    i = int(crossings[0])
    fraction = (lower[0]-x[i])/(x[i+1]-x[i])
    entry = centerline[i]+fraction*(centerline[i+1]-centerline[i])
    path = np.vstack([entry, centerline[i+1:]])
    distance_at = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    j = int(np.searchsorted(distance_at, distance))
    if j >= len(path):
        raise ValueError('进入风廊后的剩余参考路线不足指定距离')
    fraction = (distance-distance_at[j-1])/(distance_at[j]-distance_at[j-1])
    exit_point = path[j-1]+fraction*(path[j]-path[j-1])
    traversal = np.vstack([path[:j], exit_point])
    if (exit_point[0] <= lower[0] or np.any(np.diff(traversal[:,0]) < -1e-8)
            or np.any(traversal[:,1:] < lower[1:]) or np.any(traversal[:,1:] > upper[1:])):
        raise ValueError('参考航线提前离开风廊侧边或未持续向前穿越')
    upper[0] = exit_point[0]
    wind['区域_米'] = region.tolist()
    wind['风廊参考标定'] = {
        '三维参考进入点_米': entry.tolist(),
        '三维参考离开点_米': exit_point.tolist(),
        '参考弧长_米': distance,
        '参考采样周期上限_秒': SAMPLE_PERIOD,
        '说明': '沿最终参考折线计算弧长，固化世界坐标风区；实际距离依据物理状态记录复核',
    }
