"""Check paired intervention integrity and summarize whole-trial differences."""
import argparse
from copy import deepcopy
import csv
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.signal import lfilter

from assess_mountain_validation import (FEEDBACK_CONFIG, PROFILE, ROOT, audit, compare_prefix, digest, matching,
                                        read, records, reference_samples, require, summarize, terminal_metrics)
from error_analysis import paired_summary
from mountain_sensitivity import CASES
from run_mountain_comparisons import (CANDIDATE, CONTROL, DESIGNS, PAIRS, SINGLE_ARM,
                                      design, pickup_for, shutdown_for, trial_name)

METRICS = ('运输位置RMSE_米', '运输最大误差_米', '箱体峰值倾角_度', '单机峰值倾角_度',
           '推力余量_牛', '末秒最大水平误差_米', '最小机间距_米', '运输最小绳力_牛')


def check_load_cell(folder, seed, dt):
    data = records(folder, '绳力测量.csv')
    physics = np.loadtxt(folder/'山地连续接触原始记录.csv', delimiter=',', skiprows=1,
                         usecols=(0, 18, 19, 20), ndmin=2)
    matching(data[:, :4], physics, '绳力传感源与物理数据不符')
    noise = np.random.default_rng([seed, 2]).normal(0., .5, (len(data), 3))
    measured = np.maximum(0., 1.03*physics[:, 1:]+noise)
    matching(data[:, 4:7], measured, '绳力测量与种子不符')
    alpha = -np.expm1(-dt/.12)
    matching(data[:, 7:10], lfilter([alpha], [1., alpha-1.], measured, axis=0), '绳力滤波不符')


def check_case(folder, cfg, mission, seed, case, controller):
    require(cfg['敏感性工况'] == case and cfg['参数快照'] == json.loads(read(PROFILE)), '工况或机型不符')
    sensor = json.loads(read(FEEDBACK_CONFIG))
    scenario = CASES[case]
    route = deepcopy(mission.summary())
    scenario.configure(route['环境'], sensor, seed)
    require(cfg['路线快照'] == route and cfg['非理想参数来源'] == sensor, '路线、风场或执行器不符')
    require(cfg['位置姿态反馈模型']['通信时延_秒'] == sensor['通信时延_秒'], '时延设置不符')
    require(cfg['位置姿态反馈模型']['姿态噪声独立随机流'] == scenario.imu, '姿态随机流配置错误')
    preview = controller == CANDIDATE
    matching(cfg['水平前馈预览_秒'], .45 if preview else 0., '预览时间与分组不符')
    matching(cfg['反馈参考回移_秒'], sensor['通信时延_秒'] if preview else 0., '回移时间与分组不符')
    params = cfg['参数对照']
    nominal, actual = params['控制器名义对象'], params['真实仿真对象']
    require(nominal['质量_千克'] == 45. and nominal['绳长_米'] == [5.]*3
            and params['控制器执行器时间常数_秒'] == .05, '名义模型变更')
    matching(actual['质量_千克'], 45.*scenario.mass_scale, '载荷质量不符')
    matching(actual['惯量_千克平方米'], np.array(nominal['惯量_千克平方米'])*scenario.mass_scale, '载荷惯量不符')
    matching(actual['绳长_米'], [5.+scenario.cable_delta, 5., 5.], '绳长不符')
    model = ET.parse(folder/'模型.xml')
    body = model.find("worldbody/body[@name='payload']/inertial")
    matching(float(body.get('mass')), actual['质量_千克'], 'XML 质量不符')
    matching(np.fromstring(body.get('fullinertia'), sep=' '),
             np.asarray(actual['惯量_千克平方米'])[[0,1,2,0,0,1], [0,1,2,1,2,2]], 'XML 惯量不符')
    lengths = [float(item.get('range').split()[1]) for item in model.findall('tendon/spatial')]
    matching(lengths, actual['绳长_米'], 'XML 绳长不符')
    if scenario.load_cell:
        check_load_cell(folder, seed, cfg['控制步_秒'])


def compare(rows, seeds):
    result = {}
    for controller in PAIRS:
        arm = [r for r in rows if r['控制器'] == controller]
        result[controller] = summarize(arm, seeds)
        passed = [r for r in arm if r['通过']]
        if passed:
            result[controller]['通过样本均值'] = {
                name: float(np.mean([r[name] for r in passed])) for name in METRICS}
    pairs = {(r['种子'], r['控制器']): r for r in rows}
    require(len(rows) == len(pairs) == 2*len(seeds), '配对缺失或重复')
    complete = [s for s in seeds if all(pairs[s, c]['通过'] for c in PAIRS)]
    result['双方均通过的种子'] = complete
    if len(complete) >= 2:
        result['配对差值'] = {name: paired_summary(
            [pairs[s, CONTROL][name] for s in complete],
            [pairs[s, CANDIDATE][name] for s in complete]) for name in METRICS}
    return result


def combined_stats(rows, seeds):
    stats = summarize(rows, seeds)
    passed = [r for r in rows if r['通过']]
    if passed:
        metrics = (*METRICS, '结束_秒', '受风期间位置RMSE_米', '末秒实际推力峰值_牛', '起吊最大单绳张力_牛')
        stats['通过样本统计'] = {}
        for metric in metrics:
            values = np.asarray([r[metric] for r in passed])
            stats['通过样本统计'][metric] = {'均值': float(values.mean()), '最小': float(values.min()),
                                              '最大': float(values.max())}
    return stats


def recheck_original(index, key, folder, cfg, row):
    original = json.loads(read(index/(key+'.json')))
    base = ROOT/original['目录']
    old = json.loads(read(base/'输入参数.json'))
    verdict = json.loads(read(base/'结果摘要.json'))
    require(original['通过'] is verdict['通过'] and original['异常'] == verdict['异常'],
            '原始判定与索引不一致')
    require(old.get('停机减推曲线', 'linear') == 'linear', '回查缺少原始线性对照')
    def invariant(data):
        fields = dict(data)
        # Older files predate the shutdown switch; only the entry script
        # changed. Every other physics, sensing and control module must match.
        fields.pop('停机减推曲线', None)
        require(fields.pop('停机减推时间_秒', 1.5) == 1.5, '减推时长改变')
        fields.setdefault('起吊轨迹', 'direct')
        fields.setdefault('起吊参考时长_秒', 24.)
        fields.setdefault('起吊分段时刻_秒', None)
        fields.setdefault('松紧转换缓冲_米', None)
        fields.pop('源码SHA256')
        modules = dict(fields['模块SHA256'])
        modules.pop('large_mountain_ground_cycle.py')
        fields['模块SHA256'] = modules
        return fields
    require(invariant(old) == invariant(cfg), '回查与线性对照的输入不一致')
    require(digest(base/'模型.xml') == digest(folder/'模型.xml'), '回查的模型改变')
    previous = records(base, '山地连续接触原始记录.csv')
    current = records(folder, '山地连续接触原始记录.csv')
    if np.any(previous[:, 1] == 5):
        row['减推前一致周期数'] = compare_prefix(previous, current)
        row['线性末秒实际推力峰值_牛'] = terminal_metrics(previous)['末秒实际推力峰值_牛']
    else:
        require(not original['通过'] and not row['通过'] and np.array_equal(previous, current),
                '减推前终止的对照不一致')
        row['减推前一致周期数'] = len(previous)
    row['线性通过'] = original['通过']
    row['线性原始记录SHA256'] = digest(base/'山地连续接触原始记录.csv')


def assess(batch, index, output, linear_index=None):
    require((batch == 'recheck') == (linear_index is not None), '仅 recheck 需要原 stress 索引')
    if linear_index is not None:
        require(json.loads(read(linear_index/'计划.json')) == [list(t) for t in design('stress')],
                '线性对照试验计划不符')
    trials = design(batch)
    require(json.loads(read(index/'计划.json')) == [list(t) for t in trials], '试验设计不符')
    mission, reference = reference_samples()
    rows, files, versions = [], {}, {}
    for seed, case, controller in trials:
        key = trial_name(seed, case, controller)
        record = json.loads(read(index/(key+'.json')))
        folder = ROOT/record['目录']
        cfg = json.loads(read(folder/'输入参数.json'))
        check_case(folder, cfg, mission, seed, case, controller)
        require(cfg.get('起吊轨迹', 'direct') == pickup_for(batch) and cfg['物理步_秒'] == .002
                and cfg.get('起吊参考时长_秒', 24.) == 24., '起吊轨迹、时长或物理步不符合方案')
        if batch == 'staged':
            require(cfg['起吊分段时刻_秒'] == [0., 9., 15., 24.] and cfg['松紧转换缓冲_米'] == .18
                    and 'mountain_pickup.py' in cfg['模块SHA256'], '分段起吊参数不符合方案')
        require(cfg.get('停机减推曲线', 'linear') == shutdown_for(batch)
                and cfg.get('停机减推时间_秒', 1.5) == 1.5, '减推方式或时间不符合方案')
        for module, checksum in cfg['模块SHA256'].items():
            require(versions.setdefault(module, checksum) == checksum, '同一批次模块版本不同')
        row = audit(folder, seed, mission, reference, controller, nominal=False)
        if batch in SINGLE_ARM and '起飞交接_秒' in json.loads(read(folder/'结果摘要.json'))['事件']:
            # Supplemental load diagnostic. It has no role in the 11 verdicts.
            from replay_mountain_lift import replay_lift
            lift, _ = replay_lift(folder)
            row['起吊最大单绳张力_牛'] = lift['最大单绳张力_牛']
            for name in ('任一绳超过1000牛的累计时间_秒', '回放qpos最大分量差', '控制步张力最大差_牛'):
                row[name] = lift[name]
        if linear_index is not None:
            recheck_original(linear_index, key, folder, cfg, row)
        require(record['通过'] is row['通过'] and record['异常'] == row['异常'] and
                (record['种子'], record['工况'], record['控制器']) == (seed, case, controller), '索引不符')
        files[key] = {'目录': record['目录'], 'SHA256': {
            f.name: digest(f) for f in sorted(folder.iterdir()) if f.is_file()}}
        if batch not in SINGLE_ARM and controller == CANDIDATE:
            base = files[trial_name(seed, case, CONTROL)]
            require(base['SHA256']['模型.xml'] == files[key]['SHA256']['模型.xml'], '配对物理模型不一致')
        rows.append({'工况': case, '控制器': controller, '风场种子': seed+3000, **row})
        print(key, row['通过'], flush=True)
    seeds, cases = DESIGNS[batch]
    if batch in SINGLE_ARM:
        summary = {'combined': {CANDIDATE: {'起吊轨迹': pickup_for(batch), **combined_stats(rows, seeds)}}}
    else:
        summary = {case: compare([r for r in rows if r['工况'] == case], seeds) for case in cases}
    output.mkdir(parents=True, exist_ok=True)
    stats_filename = '统计' if batch in SINGLE_ARM else '配对统计'
    for name, data in [(stats_filename, summary), ('记录索引', {'模块SHA256': versions, '各次': files})]:
        (output/(name+'.json')).write_text(json.dumps(data, ensure_ascii=False, indent=2,
                                                     allow_nan=False), encoding='utf-8')
    with (output/'逐次指标.csv').open('w', newline='', encoding='utf-8-sig') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='核验配对数据和参数，生成逐次指标与配对差值')
    parser.add_argument('batch', choices=DESIGNS)
    parser.add_argument('index', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--linear-index', type=Path, help='recheck 所需的原始 stress 索引')
    args = parser.parse_args()
    assess(args.batch, args.index, args.output, args.linear_index)
