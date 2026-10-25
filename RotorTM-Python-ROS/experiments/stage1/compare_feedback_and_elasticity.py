"""Matched, deterministic offline comparisons; integrated states, no success presets."""
from proposal_phase1_core import *
from bounded_actuator import QuadWrenchActuator
from rotor_tm_control.tension_feedback import TensionFeedback
from dataclasses import replace
import csv, json, time, hashlib


def experiment(out, stiffness, feedback, kind='symmetric'):
    model, nominal, uavs, meta = configurations(kind)
    model.parameters = replace(model.parameters, axial_rigidity=stiffness)
    body = model.geometry()[0]
    body[1:, 2] = body[0, 2] + model.rho[:, 2] + model.lengths * (1 + np.array(meta['static_tension_N']) / stiffness)
    # Same independent payload velocity perturbation for both feedback settings.
    body[0, 3:6] = [.02, .01, 0]
    initial = model.state.copy()
    controls = [controller() for _ in uavs]
    for control in controls:
        control.tension_feedback = TensionFeedback()
        control.tension_feedback_enabled = feedback
    actuators = [QuadWrenchActuator(u.arm_length, u.maxF) for u in uavs]
    rows = []
    dt = .01
    failure = None
    try:
        for k in range(1801):
            t = k * dt
            b, _, rotations_, points, velocities, _ = model.geometry()
            info = model.diagnostics()
            for i, control in enumerate(controls):
                direction = points[i, 0] - points[i, -1]
                direction /= np.linalg.norm(direction)
                control.tension_feedback.update(info['top_tension'][i] * direction, t, time.monotonic())
            ref = line_reference(t)
            forces, moments, _, mu = coupled_commands(model, nominal, uavs, controls, ref)
            applied = [a.apply(f, m) for a, f, m in zip(actuators, forces, moments)]
            fa = np.array([v[0] for v in applied]); ma = np.array([v[1] for v in applied])
            # Compare allocated force with its instantaneous cable-axis projection.
            axis = points[:, 0] - points[:, -1]
            axis /= np.linalg.norm(axis, axis=1)[:, None]
            projection = axis * np.sum(axis * mu, axis=1)[:, None]
            force_target = nominal.mass * (ref[2] + nominal.Kp @ (ref[0] - b[0, :3]) + nominal.Kd @ (ref[1] - b[0, 3:6]) + [0, 0, 9.81])
            eR = .5 * np.array([(rotations_[0] - rotations_[0].T)[2, 1], (rotations_[0] - rotations_[0].T)[0, 2], (rotations_[0] - rotations_[0].T)[1, 0]])
            moment_target = -nominal.Kpe @ eR - nominal.Kde @ b[0, 10:13]
            def wrench(values):
                return np.r_[values.sum(axis=0), np.cross(model.rho, values @ rotations_[0]).sum(axis=0)]
            target = np.r_[force_target, moment_target]
            allocation_error = wrench(mu) - target
            projected_error = wrench(projection) - target
            tilt = np.degrees(np.arccos(np.clip(rotations_[0, 2, 2], -1, 1)))
            rows.append([t, *b[0, :6], *ref[0], tilt, *info['top_tension'], *fa,
                         np.linalg.norm(allocation_error[:3]), np.linalg.norm(allocation_error[3:]),
                         np.linalg.norm(projected_error[:3]), np.linalg.norm(projected_error[3:]),
                         float(np.max(np.abs(ma - moments))), float(np.min(np.array([u.maxF for u in uavs]) - fa))])
            if not np.isfinite(rows[-1]).all() or np.linalg.norm(b[0, :3] - ref[0]) > 2:
                raise RuntimeError('Divergent state; retain actual records')
            if k < 1800:
                model.step(dt, fa, ma)
    except Exception as exc:
        failure = repr(exc)
    out.mkdir(parents=True, exist_ok=False)
    header = ['时间_秒'] + ['载荷位置%s_米' % a for a in 'XYZ'] + ['载荷速度%s_米每秒' % a for a in 'XYZ'] + ['参考位置%s_米' % a for a in 'XYZ']
    header += ['载荷倾角_度'] + ['绳索%d拉力_牛' % i for i in (1, 2, 3)] + ['无人机%d实际推力_牛' % i for i in (1, 2, 3)]
    header += ['分配合力残差_牛', '分配合力矩残差_牛米', '轴向投影合力残差_牛', '轴向投影合力矩残差_牛米', '执行力矩最大偏差_牛米', '最小推力余量_牛']
    with (out / '中文原始采样.csv').open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.writer(f); writer.writerow(header); writer.writerows(rows)
    x = np.asarray(rows); error = np.linalg.norm(x[:, 1:4] - x[:, 7:10], axis=1)
    final = x[:, 0] >= 16
    summary = {'刚度参数_牛': stiffness, '拉力反馈开启': feedback, '载荷类型': kind, '异常': failure,
               '实际结束时间_秒': float(x[-1, 0]), '位置均方根误差_米': float(np.sqrt(np.mean(error ** 2))),
               '最大位置误差_米': float(error.max()), '载荷最大倾角_度': float(x[:, 10].max()),
               '末2秒最大位置误差_米': float(error[final].max()) if final.any() else None,
               '分配最大合力残差_牛': float(x[:, 17].max()), '分配最大合力矩残差_牛米': float(x[:, 18].max()),
               '方向投影最大合力残差_牛': float(x[:, 19].max()), '方向投影最大合力矩残差_牛米': float(x[:, 20].max()),
               '最小实际推力余量_牛': float(x[:, 22].min()),
               '限制': '离线已知匹配参数、理想力读数、同一有限扰动；不证明真实传感器收益或完整能力边界。'}
    config = {'基础配置': meta, '初始状态': initial.tolist(), '初态摘要': hashlib.sha256(initial.tobytes()).hexdigest(),
              '绳索刚度_牛': stiffness, '拉力反馈开启': feedback, '步长_秒': dt, '积分最大子步长_秒': .001,
              '任务': '同一0.2米五次多项式直线启停返回；载荷初始速度偏差[0.02,0.01,0]米每秒', '控制增益逐案调整': False}
    for name, value in [('结果摘要.json', summary), ('配置与初态.json', config)]:
        (out / name).write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps(summary, ensure_ascii=False), flush=True)
    return summary


if __name__ == '__main__':
    folder = Path(sys.argv[1]); folder.mkdir(parents=True, exist_ok=False)
    result = []
    for kind, stiffness in [('symmetric', 500), ('symmetric', 100), ('symmetric', 1000), ('eccentric', 500)]:
        for feedback in [False, True]:
            result.append(experiment(folder / ('%s_刚度%d_反馈%s' % (kind, stiffness, '开' if feedback else '关')), stiffness, feedback, kind))
    (folder / '全部对照结果.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
