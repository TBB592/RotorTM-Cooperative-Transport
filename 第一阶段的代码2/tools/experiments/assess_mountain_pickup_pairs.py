"""Verify unchanged plant settings and recover physical-step loads during pickup."""
import argparse
import csv
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from assess_mountain_comparisons import CANDIDATE, check_case
from assess_mountain_validation import (ROOT, audit, digest, read, records, reference_samples,
                                        require, summarize)
from error_analysis import paired_summary
from replay_mountain_lift import replay_lift
from run_mountain_pickup_pairs import HOLDOUT, PROFILES, key, trials

METRICS = ('最大单绳张力_牛', '首次承力最大端距变化率_米每秒', '起吊箱体峰值倾角_度',
           '起吊单机峰值倾角_度', '起吊最大推力请求_牛', '推力余量_牛', '交接时刻_秒',
           '运输位置RMSE_米', '末秒最大水平误差_米', '结束_秒')


LIFT_METRICS = ('最大单绳张力_牛', '首次承力最大端距变化率_米每秒', '三绳首次承力时差_秒',
                '起吊箱体峰值倾角_度', '起吊单机峰值倾角_度', '起吊最大推力请求_牛', '交接时刻_秒')


def summary(rows):
    holdout = [r for r in rows if r['种子'] in HOLDOUT]
    stats = {arm: summarize([r for r in holdout if r['起吊轨迹'] == arm], HOLDOUT)
             for arm in PROFILES}
    by_id = {(r['种子'], r['起吊轨迹']): r for r in holdout}
    complete = [s for s in HOLDOUT if all(by_id[s, arm]['通过'] for arm in PROFILES)]
    stats['双方均通过的种子'] = complete
    if len(complete) >= 2:
        stats['分段减连续'] = {name: paired_summary(*[
            [by_id[s, arm][name] for s in complete] for arm in PROFILES]) for name in METRICS}
    # A completed lift may have failed the hard-clipping criterion. Keep
    # these trials in the physical load analysis and in the denominator.
    lifted = [s for s in HOLDOUT if all('最大单绳张力_牛' in by_id[s, arm] for arm in PROFILES)]
    stats['双方均完成起吊的种子'] = lifted
    if len(lifted) >= 2:
        stats['起吊段全样本分段减连续'] = {name: paired_summary(*[
            [by_id[s, arm][name] for s in lifted] for arm in PROFILES]) for name in LIFT_METRICS}
    return stats


def common_input(cfg):
    shared = dict(cfg)
    for key_name in ('起吊轨迹', '起吊分段时刻_秒', '松紧转换缓冲_米'):
        shared.pop(key_name)
    sources = dict(shared['模块SHA256'])
    sources.pop('mountain_pickup.py', None)
    shared['模块SHA256'] = sources
    return shared


def check_settings(folder, cfg, result, trial):
    _, _, dt, profile = trial
    require(cfg['物理步_秒'] == float(ET.parse(folder/'模型.xml').find('option').get('timestep')) == dt,
            '起吊积分步长不符')
    require(cfg['起吊轨迹'] == result['起吊轨迹'] == profile and cfg['起吊参考时长_秒'] == 24.,
            '起吊轨迹或参考时长不符')
    require(cfg['停机减推曲线'] == result['停机减推曲线'] == 'septic' and cfg['停机减推时间_秒'] == 1.5,
            '两侧均须采用 1.5 秒七次减推')
    require(cfg['起吊分段时刻_秒'] == ([0., 9., 15., 24.] if profile == 'staged' else None)
            and cfg['松紧转换缓冲_米'] == (.18 if profile == 'staged' else None),
            '分段参数与试验方案不符')
    require(('mountain_pickup.py' in cfg['模块SHA256']) == (profile == 'staged'), '缺少分段模块校验')


def add_load_metrics(folder, row, output, trial):
    if '起飞交接_秒' not in json.loads(read(folder/'结果摘要.json'))['事件']:
        require(not row['通过'], '未交接却通过')
        return
    stats, substeps = replay_lift(folder)
    h = records(folder, '山地连续接触原始记录.csv')
    up = h[:, 1] == 1
    applied = records(folder, '执行器请求与实际.csv')
    row.update({k: stats[k] for k in ('交接时刻_秒', '最大单绳张力_牛', '任一绳超过1000牛的累计时间_秒',
                                      '回放核对帧数', '回放qpos最大分量差')})
    row['首次承力最大端距变化率_米每秒'] = max(stats['首次承力时端距变化率_米每秒'])
    row['三绳首次承力时差_秒'] = float(np.ptp(stats['三绳首次承力时刻_秒']))
    row['起吊箱体峰值倾角_度'] = float(h[up, 27].max())
    row['起吊单机峰值倾角_度'] = float(h[up, 28:31].max())
    row['起吊最大推力请求_牛'] = float(applied[up, 1:4].max())
    row['起吊推力峰值时刻_秒'] = float(applied[up, 0][applied[up, 1:4].max(axis=1).argmax()])
    row['起吊推力峰值机号'] = int(np.unravel_index(applied[up, 1:4].argmax(), applied[up, 1:4].shape)[1]+1)
    row['起吊100Hz张力峰值_牛'] = float(h[up, 18:21].max())
    for i in range(3):
        row[f'绳{i+1}物理步峰值_牛'] = stats['三绳峰值_牛'][i]
        row[f'绳{i+1}首次承力时刻_秒'] = stats['三绳首次承力时刻_秒'][i]
    if trial[0] == 6100:
        # Preserve the physical clock from just before the first strand
        # starts carrying load until 0.4 s after the last one engages.
        start, end = min(stats['三绳首次承力时刻_秒']), max(stats['三绳首次承力时刻_秒'])
        excerpt = substeps[(substeps[:, 0] >= start-.08) & (substeps[:, 0] <= end+.40)]
        sample = output/'开发种子'
        sample.mkdir(parents=True, exist_ok=True)
        with (sample/(key(*trial)+'.csv')).open('w', encoding='utf-8-sig', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['时间_秒']+[f'绳{i}{metric}' for metric in (
                '张力_牛', '端距_米', '端距变化率_米每秒') for i in (1, 2, 3)])
            writer.writerows(excerpt)


def assess(index, output):
    plan = trials()
    require(json.loads(read(index/'计划.json')) == [list(t) for t in plan], '起吊对照计划不符')
    mission, reference = reference_samples()
    versions, files, rows = {}, {}, []
    for trial in plan:
        seed, case, dt, profile = trial
        label = key(*trial)
        record = json.loads(read(index/(label+'.json')))
        require((record['种子'], record['工况'], record['物理步_秒'], record['起吊轨迹']) == trial,
                '起吊索引与方案不符')
        folder = ROOT/record['目录']
        cfg = json.loads(read(folder/'输入参数.json'))
        result = json.loads(read(folder/'结果摘要.json'))
        check_settings(folder, cfg, result, trial)
        check_case(folder, cfg, mission, seed, case, CANDIDATE)
        for module, checksum in cfg['模块SHA256'].items():
            require(versions.setdefault(module, checksum) == checksum, '同批模块版本不一致')
        files[label] = {'目录': record['目录'], 'SHA256': {
            f.name: digest(f) for f in sorted(folder.iterdir()) if f.is_file()}}
        fingerprint = (common_input(cfg), files[label]['SHA256']['模型.xml'])
        if profile == 'direct':
            base = fingerprint
        else:
            require(fingerprint == base, '两侧参考以外的配置或物理模型不同')
        stats = audit(folder, seed, mission, reference, CANDIDATE, nominal=False)
        require(record['通过'] is stats['通过'] and record['异常'] == stats['异常'], '起吊结果与索引不符')
        row = {'工况': case, '物理步_秒': dt, '起吊轨迹': profile, **stats}
        add_load_metrics(folder, row, output, trial)
        rows.append(row)
        print(label, row['通过'], row.get('最大单绳张力_牛'), flush=True)
    output.mkdir(parents=True, exist_ok=True)
    with (output/'逐次指标.csv').open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        writer.writeheader()
        writer.writerows(rows)
    for name, data in [('新种子统计', summary(rows)), ('记录索引', {'模块SHA256': versions, '各次': files})]:
        (output/(name+'.json')).write_text(json.dumps(data, ensure_ascii=False, indent=2,
                                                     allow_nan=False), encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='复核三组起吊开发对照和十组新种子配对')
    parser.add_argument('index', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    assess(args.index, args.output)
