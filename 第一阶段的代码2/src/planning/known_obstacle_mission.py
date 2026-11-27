"""Shared plan and runtime supervision for the old static cylindrical map."""

import numpy as np
from scipy.spatial.transform import Rotation

from corridor_environment import CorridorEnvironment, payload_geometry_center
from mountain_mission import segment_hits_cylinder
from route_planning import WaypointMission, plan_route

# Same numerical clearance allowance as corridor/mountain rope screening.
ROPE_CLEARANCE = .02


class KnownObstacleEnvironment(CorridorEnvironment):
    def __init__(self, config, cylinders):
        super().__init__({**config, '障碍包围盒_米': []})
        self.cylinders = cylinders

    def collision(self, state, payload, vehicle_radius, box_radius):
        hits = super().collision(state, payload, vehicle_radius, box_radius)
        rotation = Rotation.from_quat(state[[7,8,9,6]]).as_matrix()
        center = payload_geometry_center(state[:3], rotation, payload)
        anchors = state[:3] + (rotation @ payload.rho_vec_list).T
        vehicles = state.reshape(-1, 13)[1:, :3]
        for k, cylinder in enumerate(self.cylinders):
            if segment_hits_cylinder(center, center, cylinder, box_radius):
                hits.append(f'箱体/圆柱障碍{k}')
            for i, (vehicle, anchor) in enumerate(zip(vehicles, anchors), 1):
                if segment_hits_cylinder(vehicle, vehicle, cylinder, vehicle_radius):
                    hits.append(f'无人机{i}/圆柱障碍{k}')
                if segment_hits_cylinder(anchor, vehicle, cylinder, ROPE_CLEARANCE):
                    hits.append(f'绳索{i}/圆柱障碍{k}')
        return hits


def make_known_obstacle_mission(config, payload):
    geometry = getattr(payload, 'vehicle_geometry', {})
    for key in ('无人机保守球半径_米', '箱体尺寸_米'):
        if key not in geometry:
            raise ValueError(f'已知障碍规划缺少真实生效参数中的{key}')
    vehicle_radius = float(geometry['无人机保守球半径_米'])
    dimensions = np.asarray(geometry['箱体尺寸_米'], dtype=float)
    offset = payload_geometry_center(np.zeros(3), np.eye(3), payload)
    anchors = np.asarray(payload.rho_vec_list, dtype=float)
    lengths = np.asarray(payload.cable_length, dtype=float)
    if (payload.nquad < 1 or anchors.shape != (3,payload.nquad)
        or lengths.shape != (payload.nquad,) or dimensions.shape != (3,)
        or min(vehicle_radius, *lengths, *dimensions) <= 0
        or not np.isfinite(np.r_[vehicle_radius,dimensions,anchors.ravel(),lengths]).all()):
        raise ValueError('已知障碍规划需要有效的真实生效箱体、飞行器与系绳参数')
    # Bound the full formation around the load COM with the triangle inequality.
    # Every point along a cable segment lies within the same bound.
    max_reach = np.max(np.linalg.norm(anchors, axis=0) + lengths + max(ROPE_CLEARANCE, vehicle_radius))
    box_radius = np.linalg.norm(dimensions) / 2
    radius = float(max(np.linalg.norm(offset) + box_radius, max_reach))

    obstacles = np.asarray(config['障碍_中心XY及半径_米'], dtype=float).reshape(-1, 3)
    z = np.asarray(config.get('圆柱Z区间_米', [-1.5,1.5]), dtype=float)
    if (z.shape != (2,) or not np.isfinite(np.r_[z,obstacles.ravel()]).all()
        or z[0] >= z[1] or np.any(obstacles[:,2] <= 0)):
        raise ValueError('已知障碍地图中的圆柱尺寸或高度无效')
    cylinders = [tuple(map(float, (*row,*z))) for row in obstacles]
    env = KnownObstacleEnvironment(config, cylinders)
    route = config['路线']
    stored = np.asarray(route['路径点_米'], dtype=float)
    if (stored.ndim != 2 or stored.shape[0] < 2 or stored.shape[1] not in (2,3)
        or not np.isfinite(stored).all()):
        raise ValueError('已知障碍地图必须指定有限的起终点')
    height = float(stored[0,2]) if stored.shape[1] == 3 else 0.
    if stored.shape[1] == 3 and not np.all(stored[:,2] == height):
        raise ValueError('已知障碍旧地图只支持同高规划，请使用三维廊道或山地入口')
    relevant = [c[:3] for c in cylinders if c[3]-radius <= height <= c[4]+radius]
    bounds = np.asarray(config.get('地图范围XY_米', [-2.,-2.,10.,8.]), dtype=float)
    if bounds.shape != (4,) or not np.isfinite(bounds).all() or np.any(bounds[:2] >= bounds[2:]):
        raise ValueError('已知障碍规划地图范围应给出有效的[最小X,最小Y,最大X,最大Y]')
    try:
        xy_path = plan_route(stored[0,:2], stored[-1,:2], relevant, envelope=radius,
                             resolution=float(config['栅格分辨率_米']), bounds=bounds)
    except ValueError as exc:
        raise ValueError(f'已知障碍旧地图与真实机型几何不兼容（编队球半径 {radius:.3f} m）: {exc}') from exc
    path = np.column_stack((xy_path, np.full(len(xy_path), height)))
    if any(segment_hits_cylinder(a,b,c,radius)
           for a,b in zip(path, path[1:]) for c in cylinders):
        raise ValueError('已知障碍规划路径复核失败')
    limits = np.asarray(route.get('参考速度加速度jerk上限', [1.,.5,.25]), dtype=float)
    hold = float(route.get('终点保持_秒',
                          route.get('总任务时间_秒', 5.)-sum(route.get('各段时间_秒', []))))
    if limits.shape != (3,) or not np.isfinite(np.r_[limits,hold]).all() or np.any(limits <= 0) or hold < 0:
        raise ValueError('已知障碍参考限制应为三个有限正数，终点保持须非负')
    mission = WaypointMission(path, *limits, hold=hold)
    mission.initial_position = path[0].copy()
    base_summary = mission.summary

    def summary():
        return {
            **base_summary(),
            '有效规划包络_米': radius,
            '有效圆柱_中心XY半径及Z范围_米': [list(c) for c in cylinders],
            '终点保持_秒': hold,
            '绳索检查附加半径_米': ROPE_CLEARANCE,
            '边界': '已知同高地图；按真实生效机体、箱体偏置、吊点、绳长求取编队球。逐控制周期检查箱体、无人机和绳索与圆柱关系；不是传感避障或真机保证。',
        }
    mission.summary = summary
    return mission, env
