"""Offline checks for the fixed-seed MuJoCo mountain campaign.

The summary gives the original verdict. Cross-check the clocks, replay,
command limits, actuator response and sensor stream before counting any pass.
"""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.stats import binomtest

from large_mountain_ground_cycle import (CONTROLLER_DT, FEEDBACK_CONFIG, PROFILE, ROUTE,
                                        make_mountain_mission)
from run_mountain_validation import ROOT, SEEDS
from corridor_environment import CorridorEnvironment


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read(path):
    return path.read_text(encoding='utf-8-sig')


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def records(folder, name):
    data = np.loadtxt(folder / name, delimiter=',', skiprows=1, ndmin=2)
    require(data.size and np.isfinite(data).all(), f'{name} 数据为空或有非有限值')
    return data


def matching(actual, expected, message):
    require(np.shape(actual) == np.shape(expected) and
            np.allclose(actual, expected, atol=1e-7, rtol=0), message)


def check_actuators(table, config, force_limit, moment_limits, dt):
    """Count hard and rate limits separately, with zero initial actuator state."""
    require(table.shape[1] == 37, '执行器列数错误')
    alpha = -np.expm1(-dt / config['时间常数_秒'])
    counts = {}
    for name, columns, width, lower, upper, rate in (
        ('推力', 1, 3, 0., force_limit, config['推力变化率_牛每秒']),
        ('力矩', 10, 9, -moment_limits, moment_limits, config['力矩变化率_牛米每秒']),
    ):
        request, target, applied = np.split(table[:, columns:columns + 3*width], 3, axis=1)
        matching(target, np.clip(request, lower, upper), name+'限幅值不符')
        previous = np.vstack((np.zeros(width), applied[:-1]))
        change = (target - previous) * alpha
        matching(applied, previous + np.clip(change, -rate*dt, rate*dt), name+'执行动态不符')
        counts[name+'硬裁剪周期'] = int(np.any(abs(request-target) > 1e-8, axis=1).sum())
        counts[name+'速率受限周期'] = int(np.any(abs(change) > rate*dt + 1e-8, axis=1).sum())
    return counts


def check_feedback(feedback, h, cfg):
    """Independently reproduce the position and velocity noise in the nominal campaign."""
    idx = np.arange(0, len(h), 5)
    matching(feedback[:, 0], h[idx, 0], '反馈时间不完整')
    dt = cfg['控制步_秒']
    sensor = cfg['位置姿态反馈模型']
    delay = round(sensor['通信时延_秒']/dt)
    source = np.maximum(0, idx-delay)
    matching(feedback[:, 3], source*dt, '位置反馈时间不符')
    truth, measured, sent = feedback[:, 8:164].reshape(len(idx), 3, 4, 13).transpose(1, 0, 2, 3)
    positions = h[:, 2:14].reshape(-1, 4, 3)
    matching(truth[:, :, :3], positions[idx], '测量源位置不符')
    if sensor.get('姿态噪声独立随机流') or (
            not sensor['每轴姿态旋转向量标准差_度'] and not sensor['每轴机体角速度标准差_弧度每秒']):
        noise = np.random.default_rng(cfg['随机种子']).standard_normal((len(h), 4, 2, 3))
        noise *= np.array([sensor['每轴世界位置标准差_米'], sensor['每轴世界速度标准差_米每秒']])[:, None]
        matching(measured[:, :, :6]-truth[:, :, :6], noise[idx].reshape(-1, 4, 6), '噪声与种子不符')
        matching(sent[:, :, :3], positions[source]+noise[source, :, 0], '实际送达位置与时延不符')
    if sensor.get('姿态噪声独立随机流'):
        from scipy.spatial.transform import Rotation
        series = np.random.default_rng([cfg['随机种子'], 1]).standard_normal((len(h), 2, 4, 3))[idx]
        omega = truth[:, :, 10:] + series[:, 1]*sensor['每轴机体角速度标准差_弧度每秒']
        matching(measured[:, :, 10:], omega, '角速度噪声与种子不符')
        angles = series[:, 0] * np.deg2rad(sensor['每轴姿态旋转向量标准差_度'])
        base = Rotation.from_quat(truth[:, :, [7, 8, 9, 6]].reshape(-1, 4))
        expected = (base*Rotation.from_rotvec(angles.reshape(-1, 3))).as_quat()
        matching(measured[:, :, [7, 8, 9, 6]].reshape(-1, 4), expected, '姿态噪声与种子不符')
    matching(sent[:, 1:, 6:], measured[:, 1:, 6:], '单机本地姿态未即时送达')


def check_geometry(h, poses, model):
    """Use free-joint replay poses to reconstruct separation and tendon lengths."""
    from scipy.spatial.transform import Rotation
    centers = poses[:, 1:, :3]
    distance = np.linalg.norm(centers-np.roll(centers, 1, axis=1), axis=2)
    matching(distance.min(axis=1), h[:, 31], '机间距记录不符')
    rotation = Rotation.from_quat(poses[:, 0, [4, 5, 6, 3]]).as_matrix()
    sites = model.findall("worldbody/body[@name='payload']/site")
    rho = np.array([np.fromstring(site.get('pos'), sep=' ') for site in sites])
    anchors = poses[:, :1, :3] + np.einsum('nij,kj->nki', rotation, rho)
    matching(np.linalg.norm(centers-anchors, axis=2), h[:, 21:24], '绳端点距离不符')


def compare_prefix(first, second):
    starts = []
    for history in (first, second):
        indices = np.flatnonzero(history[:, 1] == 5)
        require(len(indices) > 0, '未进入三机承重后的减推段')
        starts.append(int(indices[0]))
    require(starts[0] == starts[1] and np.array_equal(first[:starts[0]], second[:starts[1]]),
            '减推开始前的状态或时刻不同，不能单独归因于减推曲线')
    matching(first[:, 0], second[:, 0], '对照时长不相同')
    matching(first[:, 1], second[:, 1], '阶段时序不相同')
    return starts[0]


def terminal_metrics(h):
    """Use recorded times exactly, even at the floating-point window boundary."""
    last = h[h[:, 0] >= h[-1, 0]-1.]
    return {'末秒实际推力峰值_牛': float(np.abs(last[:, 24:27]).max()),
            '末秒绳力峰值_牛': float(last[:, 18:21].max()),
            '末秒速度峰值_米每秒': float(last[:, 32:36].max())}


def check_pad_projection(h, poses, model, old_phase, weights):
    """Rebuild the horizontal footprint of each rotated box from the XML."""
    from scipy.spatial.transform import Rotation
    shapes = model.findall('worldbody/body/geom')
    halves = np.array([np.fromstring(g.get('size'), sep=' ') for g in shapes])
    rotation = Rotation.from_quat(poses[:, :, [4, 5, 6, 3]].reshape(-1, 4))
    matrices = rotation.as_matrix().reshape(len(h), 4, 3, 3)
    edges = np.einsum('nbij,bj->nbi', np.abs(matrices[:, :, :2, :]), halves)
    pads = [model.find(f"worldbody/geom[@name='{n}_pad']") for n in ('launch', 'summit')]
    def coordinates(key):
        xy = np.array([np.fromstring(p.get(key), sep=' ')[:2] for p in pads])
        return xy[(old_phase >= 2).astype(int), None]
    gap = coordinates('size')-abs(poses[:, :, :2]-coordinates('pos'))-edges
    margin = gap.min(axis=2)
    matching(margin, h[:, 42:46], '平台投影余量与回放不符')
    return np.where(h[:, 14:18] > .02*weights, margin, np.inf).min(axis=0)


def check_completed(h, poses, model, cfg, result, counts, actual_weights, target):
    """Cross-check every acceptance item on full histories, including failed tails.

    Rows record the phase AFTER a transition. The pad selection and contact
    observations are computed before that transition. Do not use this routine
    on interrupted runs, whose final failing sample may not be in the CSV.
    """
    phase = h[:, 1]
    previous = np.r_[0., phase[:-1]]
    changes = np.r_[True, phase[1:] != phase[:-1]]
    require(np.array_equal(phase[changes], np.arange(7)), '阶段顺序错误')
    clock = h[changes, 0]
    events = result['事件']
    for name, t in zip(('四体初始承重', '起飞交接', '山顶接管', '箱体承重松绳',
                        '三机接触持续', '三机推力归零'), clock[1:]):
        matching(t, events[name+'_秒'], name+'时刻不符')
    dt = cfg['控制步_秒']
    for elapsed in (clock[6]-clock[5], h[-1, 0]-clock[6]):
        require(1.5-1e-8 <= elapsed <= 1.5+dt+1e-8, '减推或静置时长不符')

    # Stage and contact gates retain the nominal payload weight. Final
    # support acceptance uses the actual mass, including the +5% trial.
    weights = actual_weights.copy()
    if '参数对照' in cfg:
        weights[0] *= (cfg['参数对照']['控制器名义对象']['质量_千克'] /
                       cfg['参数对照']['真实仿真对象']['质量_千克'])
    margin = check_pad_projection(h, poses, model, previous, weights)
    matching(margin, result['各体承重时最小平台边界余量_米'], '最小承重余量不符')
    departures = ((previous[:, None] == 1) & (h[:, 15:18] < .02*weights[1:])
                  & (poses[:, 1:, 2] > poses[0, 1:, 2]+.15))
    arrivals = (previous[:, None] == 4) & (h[:, 15:18] > .02*weights[1:])
    for key, mask in [('离地', departures), ('触地', arrivals)]:
        require(mask.any(axis=0).all(), key+'时刻缺失')
        matching(h[np.argmax(mask, axis=0), 0], result['各机检测'+key+'时刻_秒'], key+'时刻不符')
    box = (previous == 3) & (h[:, 14] > .02*weights[0])
    require(box.any(), '箱体触地时刻缺失')
    matching(h[np.argmax(box), 0], events['箱体触地_秒'], '箱体触地时刻不符')
    last = h[h[:, 0] >= h[-1, 0]-1.]
    tail = terminal_metrics(h)
    error = np.linalg.norm(last[:, 2:4]-target, axis=1).max()
    matching(error, result['箱体末1秒最大水平误差_米'], '交付误差不符')
    matching(last[:, 14:18].mean(axis=0), result['末秒平均地面反力_牛'], '末秒支撑力不符')
    matching(result['合格位置误差门槛_米'], .20, '交付验收门槛变更')
    for key, value in tail.items():
        if key in result:
            matching(value, result[key], key+'不符')
    support = last[:, 14:18]
    checks = {
        '到达最终地面状态': phase[-1] == 6,
        '四体初始承重': np.all(h[previous == 0, 14:18][-50:] > .95*weights),
        '三机均单独检测离地': departures.any(axis=0).all(),
        '支撑时四体的几何投影均在平台内': np.all(np.isfinite(margin) & (margin >= 0.)),
        '空中接管和完成山地路线': np.any(phase == 2) and np.any(phase == 3),
        '三机触地归零': arrivals.any(axis=0).all() and np.any(phase == 6),
        '末秒地面承接静重': np.all((support >= .95*actual_weights) & (support <= 1.05*actual_weights)),
        '末秒绳力与推力为零且静止': (tail['末秒绳力峰值_牛'] < .001 and tail['末秒实际推力峰值_牛'] < .001
                                and tail['末秒速度峰值_米每秒'] < .05),
        '末秒箱体距水平目标不超过0.20米': error <= .20,
        '无聚合推力硬裁剪': counts['推力硬裁剪周期'] == 0,
        '无聚合力矩硬裁剪': counts['力矩硬裁剪周期'] == 0,
    }
    require(checks == result['各项'], '验收逐项判定与实际记录不符')


def check_wind(fly, environment, elapsed, result):
    """Replay the prescribed wind on the recorded positions, never an assumed track."""
    field = CorridorEnvironment(environment)
    lower, upper = np.array(environment['廊道扰动']['区域_米'])
    xyz = fly[:, 2:5]
    inside = np.all((xyz > lower) & (xyz < upper), axis=1)
    predicted = np.zeros((len(fly), 3))
    for i in np.flatnonzero(inside):
        predicted[i] = field.wrench(xyz[i], elapsed[i])[0]
    matching(predicted, fly[:, 36:39], '风载与位置、风场种子或时钟不符')
    amplitude = np.linalg.norm(predicted, axis=1)
    active = amplitude > 1e-9
    length = np.linalg.norm(np.diff(xyz, axis=0), axis=1)[active[1:] & active[:-1]].sum()
    matching(length, result['风区非零外力轨迹长度估计_米'], '风区距离不符')
    matching(amplitude.max(), result['峰值风力_牛'], '峰值风力不符')


def reference_samples():
    mission, _ = make_mountain_mission(json.loads(read(ROUTE)))
    times = np.arange(0., mission.duration + CONTROLLER_DT, CONTROLLER_DT)
    return mission, np.array([mission.sample(t)[0] for t in times])


def audit(folder, seed, mission, reference, controller='formation_matched', nominal=True):
    cfg = json.loads(read(folder/'输入参数.json'))
    result = json.loads(read(folder/'结果摘要.json'))
    require(seed == cfg['随机种子'] == result['种子'] == cfg['位置姿态反馈模型']['随机种子'], '种子不符')
    require(cfg['工况'] == result['工况'] == 'noise_delay_actuator' and cfg['执行器实际启用']
            and cfg['起飞控制器'] == result['起飞控制器'] == controller, '工况或控制器错误')
    require(len(result['各项']) == 11 and all(type(v) is bool for v in result['各项'].values())
            and result['通过'] is all(result['各项'].values()), '验收项目或总判定不一致')
    params = cfg['参数快照']
    if nominal:
        require(cfg['非理想参数来源'] == json.loads(read(FEEDBACK_CONFIG)) and
                params == json.loads(read(PROFILE)) and cfg['路线快照'] == mission.summary(),
                '名义参数或路线与快照不符')
    dt = cfg['控制步_秒']
    require(dt == CONTROLLER_DT, '控制周期不符')
    model = ET.parse(folder/'模型.xml')
    inertials = model.findall('worldbody/body/inertial')
    masses = np.array([float(i.get('mass')) for i in inertials])
    gravity = -float(model.find('option').get('gravity').split()[-1])
    actuator = cfg['非理想参数来源']['执行器']
    limits = np.array([float(v) for i in inertials[1:] for v in i.get('fullinertia').split()[:3]])
    limits *= actuator['假设角加速度预算_弧度每二次方秒']
    budget = params['能力接口']['每机最大总推力_牛']
    a = records(folder, '执行器请求与实际.csv')
    h = records(folder, '山地连续接触原始记录.csv')
    require(len(h) == result['任务采样数'], '采样数不符')
    matching(h[:, 0], np.arange(len(h))*dt, '物理时间缺帧')
    matching(a[:, 0], h[:, 0], '执行器时间缺帧')
    matching(a[:, 7:10], h[:, 24:27], '物理记录与实际推力不符')
    counts = check_actuators(a, actuator, budget, limits, dt)
    require(counts['推力硬裁剪周期'] == result['总推力裁剪周期数'] and
            counts['力矩硬裁剪周期'] == result['聚合力矩硬裁剪周期数'], '裁剪周期数不符')
    with np.load(folder/'积分姿态回放.npz') as replay:
        matching(replay['time'], h[:, 0], '回放时间不符')
        poses = replay['qpos'].reshape(-1, 4, 7)
        matching(poses[:, :, :3].reshape(-1, 12), h[:, 2:14], '回放位置不符')
        check_geometry(h, poses, model)
        # arccos is ill-conditioned for a level body. Compare the body Z
        # projection before arccos, including the near-zero ground samples.
        projected = 1.-2.*np.sum(poses[:, :, 4:6]**2, axis=2)
        tilt = np.degrees(np.arccos(np.clip(projected, -1, 1)))
        require(np.max(abs(np.cos(np.radians(h[:, 27:31]))-projected)) < 1e-12, '回放倾角不符')
    if result['异常'] is None:
        check_feedback(records(folder, '飞控反馈采样.csv'), h, cfg)
    fly = h[h[:, 1] == 2]
    stats = {'种子': seed, '通过': result['通过'], '停止阶段': result['停止阶段'],
             '异常': result['异常'], '结束_秒': result['最后时间_秒'],
             '箱体峰值倾角_度': result['各体峰值倾角_度'][0],
             '单机峰值倾角_度': max(result['各体峰值倾角_度'][1:]),
             '最小机间距_米': result['最低机间中心距_米'], '推力请求峰值_牛': float(a[:, 1:4].max()),
             '推力余量_牛': float(budget-a[:, 1:4].max()), **counts,
             '末秒最大水平误差_米': result['箱体末1秒最大水平误差_米'],
             '受风距离_米': result['风区非零外力轨迹长度估计_米'],
             '峰值风力_牛': result['峰值风力_牛']}
    if not nominal:
        stats['失败项'] = '、'.join(k for k, ok in result['各项'].items() if not ok)
        if result['异常'] is None:
            stats.update(terminal_metrics(h))
    if len(fly):
        matching(fly[:, 0]-result['事件']['起飞交接_秒'], np.arange(len(fly))*dt, '运输时钟不连续')
        check_wind(fly, cfg['路线快照']['环境'], fly[:, 0]-result['事件']['起飞交接_秒'], result)
        errors = np.linalg.norm(fly[:, 2:5] - reference[:len(fly)], axis=1)
        stats.update(运输位置RMSE_米=float(np.sqrt(np.mean(errors**2))),
                     运输最大误差_米=float(errors.max()), 最大误差时刻_秒=float(fly[np.argmax(errors), 0]),
                     运输最小绳力_牛=float(fly[:, 18:21].min()))
        windy = np.linalg.norm(fly[:, 36:39], axis=1) > 1e-9
        if not nominal and windy.any():
            stats['受风期间位置RMSE_米'] = float(np.sqrt(np.mean(errors[windy]**2)))
            stats['受风期间最大误差_米'] = float(errors[windy].max())
    if result['通过']:
        require(result['异常'] is None, '通过记录存在异常')
    if result['异常'] is None:
        check_completed(h, poses, model, cfg, result, counts, masses*gravity,
                        mission.sample(mission.duration)[0][:2])
        require(abs(len(fly)*dt-mission.duration) <= dt and np.any(fly[:, 36:39]), '路线或风区记录不完整')
        matching(np.max(tilt, axis=0), result['各体峰值倾角_度'], '峰值倾角不符')
        matching(h[:, 31].min(), stats['最小机间距_米'], '摘要机间距不符')
        matching(h[-1, 0], stats['结束_秒'], '结束时刻不符')
        require(not np.any(h[h[:, 1] != 2, 36:39]), '空中阶段外存在风载')
        safety = params['控制约束']
        require(h[:, 27].max() <= safety['载荷倾角限制_度'] and
                h[:, 28:31].max() <= safety['合力锥半角_度'] and
                h[:, 31].min() > max(safety['中心距离下限_米'], 2*params['几何']['无人机保守球半径_米']),
                '实际姿态或间距越限')
    return stats


def summarize(rows, seeds):
    require(sorted(row['种子'] for row in rows) == sorted(seeds), '样本有遗漏、重复或替换')
    n = len(rows)
    k = sum(row['通过'] for row in rows)
    interval = binomtest(k, n).proportion_ci(confidence_level=.95, method='exact')
    return {'运行数': n, '通过数': k, '通过比例': k/n, '二项精确95%区间': list(interval)}


def write_results(output, rows, seeds):
    summary = summarize(rows, seeds)
    fields = list(dict.fromkeys(key for row in rows for key in row))
    output.mkdir(parents=True, exist_ok=True)
    with (output/'逐次指标.csv').open('w', newline='', encoding='utf-8-sig') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    (output/'统计.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
    print(summary, flush=True)


def main():
    parser = argparse.ArgumentParser(description='从原始记录复核三十组联合验收')
    parser.add_argument('index', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    mission, reference = reference_samples()
    rows = []
    sources = set()
    files = {}
    for seed in SEEDS:
        record = json.loads(read(args.index / f'{seed}.json'))
        folder = ROOT / record['目录']
        row = audit(folder, seed, mission, reference)
        require(record['种子'] == seed and record['通过'] is row['通过'], '索引与结果不符')
        sources.add(json.loads(read(folder/'输入参数.json'))['源码SHA256'])
        files[str(seed)] = {'目录': record['目录'], 'SHA256': {
            f.name: digest(f) for f in sorted(folder.iterdir()) if f.is_file()}}
        rows.append(row)
        print(seed, row['通过'], flush=True)
    require(len(sources) == 1, '批次中途更换了控制程序')
    write_results(args.output, rows, SEEDS)
    (args.output/'记录索引.json').write_text(json.dumps({'源码SHA256': sources.pop(), '各次': files},
                                           ensure_ascii=False, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
