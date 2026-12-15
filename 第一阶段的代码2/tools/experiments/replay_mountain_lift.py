"""Replay the ground-to-handoff interval at the original MuJoCo substep.

Read only the applied aggregate commands, XML and initial conditions. Never
copy a saved pose into the simulation. The archived 100 Hz poses are required
as an independent check before reporting any 500 Hz constraint forces.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from large_ground_cycle import NAMES, rope_tensions


def summarize_lift(data, dt):
    if (data.ndim != 2 or data.shape[1] != 10 or not len(data) or not np.isfinite(dt) or dt <= 0.
            or not np.allclose(data[:, 0], np.arange(len(data))*dt, rtol=0., atol=1e-8)):
        raise ValueError('物理步时钟或列数错误')
    time = data[:, 0]
    tension = data[:, 1:4]
    speed = data[:, 7:10]
    if not np.all(np.isfinite(data)) or not np.all(np.max(tension, axis=0) > 0.):
        raise ValueError('起吊子步数据无效或有绳索未承载')
    starts = np.argmax(tension > 0., axis=0)
    peaks = np.argmax(tension, axis=0)
    return {'物理步_秒': dt, '物理步数': len(time),
            '三绳首次承力时刻_秒': time[starts].tolist(),
            '首次承力时端距变化率_米每秒': speed[starts, np.arange(3)].tolist(),
            '三绳峰值_牛': tension.max(axis=0).tolist(),
            '三绳峰值时刻_秒': time[peaks].tolist(),
            '任一绳超过1000牛的累计时间_秒': float(np.sum(tension.max(axis=1) > 1000.)*dt),
            '最大单绳张力_牛': float(tension.max())}


def replay_lift(folder):
    import mujoco as mj
    result = json.loads((folder/'结果摘要.json').read_text(encoding='utf-8-sig'))
    cfg = json.loads((folder/'输入参数.json').read_text(encoding='utf-8-sig'))
    end = result['事件']['起飞交接_秒']
    ctrl = cfg['控制步_秒']
    model = mj.MjModel.from_xml_path(str(folder/'模型.xml'))
    dt = model.opt.timestep
    count = round(end/ctrl)
    ratio = round(ctrl/dt)
    if (model.opt.integrator != mj.mjtIntegrator.mjINT_IMPLICITFAST
            or count < 1 or ratio < 1 or not np.isclose(ratio*dt, ctrl)
            or not np.isclose(count*ctrl, end, rtol=0., atol=1e-8)
            or cfg['物理步_秒'] != dt or model.ntendon != 3 or model.nq != 28):
        raise ValueError('模型、物理步或交接时刻不符')
    path = folder/'执行器请求与实际.csv'
    if not path.exists():
        path = folder/'起吊执行器_100Hz.csv'
    a = np.loadtxt(path, delimiter=',', skiprows=1, max_rows=count, ndmin=2)
    with np.load(folder/'积分姿态回放.npz') as saved:
        poses = saved['qpos'][:count+1]
        time = saved['time'][:count+1]
    if (a.shape != (count, 37) or poses.shape != (count+1, model.nq)
            or time.shape != (count+1,) or not np.isfinite(a).all() or not np.isfinite(poses).all()
            or not np.allclose(time, np.arange(count+1)*ctrl, atol=1e-8, rtol=0.)
            or not np.array_equal(time[:-1], a[:, 0])):
        raise ValueError('起吊阶段执行器记录或回放缺帧')
    history = folder/'山地连续接触原始记录.csv'
    if history.is_file():
        sampled = np.loadtxt(history, delimiter=',', skiprows=1, max_rows=count,
                             usecols=(0, 18, 19, 20), ndmin=2)
    else:
        # The compact replay includes the same physical source in the
        # load-cell table, before the simulated measurement bias or noise.
        sampled = np.loadtxt(folder/'起吊绳力测量_100Hz.csv', delimiter=',', skiprows=1,
                             usecols=(0, 1, 2, 3), ndmin=2)
    if (sampled.shape != (count, 4) or not np.isfinite(sampled).all()
            or not np.array_equal(time[:-1], sampled[:, 0])):
        raise ValueError('起吊张力记录和回放时钟不符')
    aircraft = [model.body(n).id for n in NAMES[1:]]
    starts = [model.jnt_qposadr[model.joint(n).id]+3 for n in NAMES[1:]]
    state = mj.MjData(model)
    data = np.empty((count*ratio, 10))
    max_difference = 0.
    observed = np.empty((count, 3))
    # No wind before handoff. Gravity, contact and tendon forces come from
    # the same XML. Preserve both the controller-rate forward solve and the
    # changing body/world transform within each held command interval.
    for i, command in enumerate(a):
        mj.mj_forward(model, state)
        observed[i] = rope_tensions(mj, state)
        max_difference = max(max_difference, np.max(np.abs(state.qpos-poses[i])))
        for j in range(ratio):
            for k, (body, start) in enumerate(zip(aircraft, starts)):
                q = state.qpos[start:start+4]
                rot = Rotation.from_quat(q[[1, 2, 3, 0]]).as_matrix()
                state.xfrc_applied[body, :3] = command[7+k]*rot[:, 2]
                state.xfrc_applied[body, 3:] = rot@command[28+3*k:31+3*k]
            row = data[i*ratio+j]
            row[0] = state.time
            mj.mj_step(model, state)
            # implicitfast leaves the just-solved constraint quantities for
            # the start of this substep in the data arrays.
            row[1:4] = rope_tensions(mj, state)
            row[4:7] = state.ten_length
            row[7:10] = state.ten_velocity
    max_difference = float(max(max_difference, np.max(np.abs(state.qpos-poses[-1]))))
    if not np.isfinite(max_difference) or max_difference > 1e-8:
        raise ValueError(f'重积分与原姿态记录不一致，最大分量差 {max_difference}')
    error = float(np.abs(observed-sampled[:, 1:]).max())
    if not np.isfinite(error) or error > 1e-6:
        raise ValueError(f'控制步张力与原始解算不一致，最大差 {error} 牛')
    summary = summarize_lift(data, dt)
    summary.update({'种子': result['种子'], '交接时刻_秒': end, '回放核对帧数': len(poses),
                    '回放qpos最大分量差': max_difference, '控制步张力最大差_牛': error,
                    '物理引擎': 'MuJoCo '+mj.__version__})
    return summary, data


def write_lift(output, summary, data):
    output.mkdir(exist_ok=True, parents=True)
    (output/'起吊子步摘要.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False,
                                                     allow_nan=False), encoding='utf-8')
    with (output/'起吊物理步.csv').open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['时间_秒']+[f'绳{i}{metric}' for metric in (
            '张力_牛', '端距_米', '端距变化率_米每秒') for i in (1, 2, 3)])
        writer.writerows(data)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='从已施加的力和力矩重新积分起吊段并核对姿态回放')
    parser.add_argument('run', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    summary, data = replay_lift(args.run)
    write_lift(args.output, summary, data)
    print(json.dumps(summary, ensure_ascii=False))
