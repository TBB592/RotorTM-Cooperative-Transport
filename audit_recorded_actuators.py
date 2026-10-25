#!/usr/bin/env python3
"""Check published actuator samples against the same run's frozen configuration."""
import json
import sys
from pathlib import Path
import numpy as np
import yaml


def audit(directory):
    import rosbag
    directory = Path(directory)
    evidence = json.loads((directory / '实验配置与版本.json').read_text(encoding='utf-8'))['启动冻结证据']
    files = {entry['路径']: entry for entry in evidence['files']}
    argv = evidence['仿真进程启动参数']
    mechanism = yaml.safe_load(files[argv[3]]['原始内容'])
    config_root = argv[2]
    thrust_limits = []
    for robot in mechanism['robot_list']:
        p = str(Path(config_root) / (robot + '.yaml'))
        u = yaml.safe_load(files[p]['原始内容'])
        thrust_limits.append(u['num_props'] * u['motor_coefficients'] * u['max_rpm'] ** 2)
    thrust_limits = np.asarray(thrust_limits)
    force_rows, rotor_rows = [], []
    bags = list(directory.glob('原始消息.bag'))
    if len(bags) != 1:
        raise ValueError('没有唯一完整原始包，不能把未完成包当作已验证数据')
    with rosbag.Bag(str(bags[0])) as bag:
        for topic, message, stamp in bag.read_messages(topics=['/system/applied_thrust', '/system/rotor_forces']):
            values = np.asarray(message.data, dtype=float)
            if not np.isfinite(values).all():
                raise ValueError('执行器消息含非有限数值')
            (force_rows if topic == '/system/applied_thrust' else rotor_rows).append(values)
    if not force_rows or not rotor_rows:
        raise ValueError('缺少执行器话题，不判定通过')
    total = np.asarray(force_rows)
    rotor = np.asarray(rotor_rows).reshape(-1, len(thrust_limits), 4)
    result = {'数据范围': '同一原始包中的执行器发布采样，包含起飞和空中阶段',
              '各机推力上限_牛': thrust_limits.tolist(), '推力采样数': len(total), '旋翼采样数': len(rotor),
              '各机最大实际推力_牛': total.max(axis=0).tolist(),
              '最小实际推力余量_牛': float(np.min(thrust_limits - total)),
              '总推力边界通过': bool(np.all(total >= -1e-9) and np.all(total <= thrust_limits + 1e-9)),
              '旋翼推力边界通过': bool(np.all(rotor >= -1e-9) and np.all(rotor <= thrust_limits[None, :, None] / 4 + 1e-9)),
              '限制': '只验证发布采样的推力范围，不保证连续时刻、绳索强度、完整碰撞或硬件安全。'}
    (directory / '执行器边界核查.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    return result


if __name__ == '__main__':
    print(json.dumps(audit(sys.argv[1]), ensure_ascii=False, indent=2))
