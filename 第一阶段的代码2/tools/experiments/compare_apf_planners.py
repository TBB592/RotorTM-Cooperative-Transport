"""Offline A* and APF comparison. This tool does not run a flight simulation."""
import hashlib
import json
import sys
import time
from pathlib import Path

import numpy as np

CODE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(CODE))
import project_paths
from artificial_potential import plan_apf
from corridor_environment import plan_3d
from mountain_mission import MountainEnvironment, random_cylinders
from route_planning import plan_route, segment_clear


def comparison(name, start, goal, obstacles, envelope, bounds, resolution,
               astar, extra_clear=None):
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    influence = 3 * resolution

    began = time.perf_counter()
    potential = plan_apf(start, goal, obstacles, envelope=envelope,
                         bounds=bounds, step=resolution, influence=influence,
                         extra_clear=extra_clear)
    apf_seconds = time.perf_counter() - began
    began = time.perf_counter()
    try:
        a_path = astar()
        a_reason = '到达目标'
    except ValueError as exc:
        a_path, a_reason = np.zeros((0, 2)), str(exc)
    a_seconds = time.perf_counter() - began

    def describe(path, reached, reason, elapsed):
        checked = all(segment_clear(a, b, obstacles, envelope)
                      and (extra_clear is None or extra_clear(a, b))
                      for a, b in zip(path[:-1], path[1:]))
        clearances = []
        for a, b in zip(path[:-1], path[1:]):
            delta = b - a
            for x, y, radius in obstacles:
                centre = np.array([x, y])
                progress = np.clip(np.dot(centre-a, delta)/np.dot(delta, delta), 0., 1.)
                clearances.append(np.linalg.norm(a+progress*delta-centre) - radius - envelope)
        return {
            '到达': bool(reached), '原因': reason, '耗时_秒': elapsed,
            '独立线段复核': checked if len(path) > 1 else None,
            '折线路程_米': float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()),
            '到目标剩余距离_米': float(np.linalg.norm(path[-1]-goal)) if len(path) else None,
            '膨胀圆障额外最小净空_米': float(min(clearances)) if clearances else None,
            '折线顶点XY_米': path.tolist(),
        }

    a_reached = bool(len(a_path) and np.allclose(a_path[-1], goal))
    return {
        '场景': name, '起点XY_米': start.tolist(), '目标XY_米': goal.tolist(),
        '地图XY低高界_米': list(bounds), '圆障XY及半径_米': obstacles,
        '水平膨胀_米': envelope, 'A星网格和APF最大步长_米': resolution,
        'APF斥力作用范围_米': influence,
        'A星': describe(a_path, a_reached, a_reason, a_seconds),
        'APF': {
            **describe(potential.path, potential.reached, potential.reason, apf_seconds),
            '迭代次数': potential.iterations,
        },
    }


def main():
    records = []
    bounds = [-2., -4., 12., 4.]
    for name, offset in [('偏置单柱', .60), ('正对单柱', 0.)]:
        obstacles = [[5., offset, 1.]]
        records.append(comparison(
            name, [0, 0], [10, 0], obstacles, .2, bounds, .25,
            lambda: plan_route([0, 0], [10, 0], obstacles, .2, .25, bounds),
        ))

    route = CODE/'参数设置/运输任务/山地圆柱运输任务.json'
    config = json.loads(route.read_text(encoding='utf-8'))
    config['圆柱障碍_米'] = random_cylinders(config['随机圆柱布局'], config['山地'])
    environment = MountainEnvironment(config)
    start, goal = config['必经点_米'][:2]
    z = config['山脚固定高度_米']
    assert start[2] == goal[2] == z, '此比较要求山脚路线为固定高度'
    # Match the production A* path's obstacle inflation, including its additional 1 m.
    envelope = config['编队保守球半径_米']+1.
    xmin, ymin, _, xmax, ymax, _ = config['地图范围_米']
    active = [c[:3] for c in environment.cylinders if c[3]-envelope <= z <= c[4]+envelope]
    records.append(comparison(
        '当前山地场景的固定高度山脚段',
        start[:2], goal[:2], active, envelope, [xmin, ymin, xmax, ymax],
        config['栅格_米'],
        lambda: plan_3d(start, goal, [], envelope, config['栅格_米'],
                        [xmin, ymin, z, xmax, ymax, z],
                        extra_clear=lambda a, b: environment.clear(a, b, envelope))[:, :2],
        extra_clear=lambda a, b: environment.clear(np.r_[a,z], np.r_[b,z], envelope),
    ))
    out = CODE.parent/'报告/可信度审计_20261121'
    out.mkdir(parents=True, exist_ok=True)
    payload = {
        '边界': '比较二维固定高度的路径几何；不执行时间参数化、完整任务、飞控或实际机体净空验收。',
        '参数依据': '山脚比较复用当前种子、膨胀范围和网格。APF步长为网格，斥力范围为三倍步长，是对照尺度选择，未按结果调参。',
        '山地任务配置SHA256': hashlib.sha256(route.read_bytes()).hexdigest(),
        '山地障碍种子': config['随机圆柱布局']['随机种子'],
        '各例': records,
    }
    (out/'APF规划对照.json').write_text(json.dumps(payload, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    for record in records:
        for method in ('A星', 'APF'):
            value = record[method]
            print(record['场景'], method, value['到达'], value['原因'],
                  f"路程 {value['折线路程_米']:.3f} m",
                  f"剩余 {value['到目标剩余距离_米']} m",
                  f"耗时 {value['耗时_秒']:.4f} s", flush=True)


if __name__ == '__main__':
    main()
