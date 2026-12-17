"""Offline supplementary checks. Preserve original verdicts and sample clocks."""
import argparse
import csv
import io
import json
from pathlib import Path
import subprocess

import numpy as np

from assess_mountain_validation import ROOT, digest, matching, reference_samples, require

PEER = '45e9c1dea3ff5a53224b32ccc8a575b39e367de4'
REPORT = ROOT/'报告/山地队形配对_20261215'


def peer(path):
    return subprocess.check_output(['git', 'show', PEER+':'+path], cwd=ROOT).decode('utf-8-sig')


def check_peer():
    base = '交接/三机协同吊运/02_实验与回放/08_单绳测力容错'
    trials = list(csv.DictReader(io.StringIO(peer('报告/单绳容错_20261215/容错验收.csv'))))
    require(len(trials) == 8, 'E11 分组缺失')
    for i, row in enumerate(trials, 1):
        folder = f"{base}/{i:02d}_{row['名称']}/"
        cfg = json.loads(peer(folder+'参数来源.json'))
        verdict = json.loads(peer(folder+'任务验收.json'))
        require(cfg['物理积分步_秒'] == .005 and cfg['控制周期_秒'] == .01, 'E11 时钟不符')
        require(cfg['真实载荷质量_千克'] == 45 and cfg['实际生效参数']['真实生效参数']['绳长_米'] == [5.]*3,
                'E11 质量或绳长不符')
        require(verdict['通过'] == (row['通过'] == 'True'), 'E11 该批统一验收与汇总不符')
        data = np.loadtxt(io.StringIO(peer(folder+'单绳重建.csv')), delimiter=',', skiprows=1)
        active = data[:, 2] > 0
        failures = cfg['研究实验配置']['标量测力']['失效区间']
        require(active.sum() == int(row['重建周期数']) == (200 if len(failures) == 1 else 0),
                '重建数与故障配置不符')
        if active.any():
            channel, start, end = failures[0]
            require(np.all(data[active, 2] == channel), '重建通道不符')
            matching(data[active, 1], np.arange(start, end, .01), '重建采样窗不符')
            require(np.all((data[active, 3] > 10) & (data[active, 3] < 1000)
                           & (data[active, 4] <= 12)), '越过重建边界')
        print(row['名称'], row['通过'], int(active.sum()))


def measure(folder, source, ref):
    def load(name, columns):
        path = folder/name
        require(digest(path) == source['SHA256'][name], '原始文件不匹配 '+str(path))
        return np.loadtxt(path, delimiter=',', skiprows=1, usecols=columns)
    h = load('山地连续接触原始记录.csv', [0, 1, 2, 3, 4, 18, 19, 20, 32])
    trace = load('飞控反馈采样.csv', [0, *[8+13*i+j for i in (1, 2, 3) for j in (3, 4, 5)]])
    matching(trace[:, 0], h[::5, 0], '反馈记录时钟错位')
    air = h[h[:, 1] == 2]
    require(len(air) == len(ref)-1, '未覆盖全段')
    matching(air[:, 0]-air[0, 0], np.arange(len(air))*.01, '运输时间不连续')
    err = np.linalg.norm(air[:, 2:5]-ref[:len(air)], axis=1)
    matching(err.max(), float(source['peak']), '位置峰值复核不符')
    path = folder/'积分姿态回放.npz'
    require(digest(path) == source['SHA256'][path.name], '回放文件不匹配')
    with np.load(path) as replay:
        matching(replay['time'], h[:, 0], '位姿记录时间不一致')
        q = replay['qpos'][h[:, 1] == 2, 3:7]
    # Use the last 3 s of airborne transport only, before descent.
    end = air[:, 0] >= air[-1, 0]-3.
    w = q[end, 0]/np.linalg.norm(q[end], axis=1)
    angle = np.degrees(2*np.arccos(np.clip(abs(w), 0., 1.))).max()
    pos, speed = err[end].max(), air[end, 8].max()
    v = trace[h[::5, 1] == 2, 1:].reshape(-1, 3)
    xy, up, down = np.linalg.norm(v[:, :2], axis=1).max(), v[:, 2].max(), -v[:, 2].min()
    return {'运输位置峰值_m': err.max(), '位置不超0.5m': err.max() <= .5,
            '运输最小绳力_N': air[:, 5:8].min(), '绳力大于0.5N': air[:, 5:8].min() > .5,
            '箱体峰速_mps': air[:, 8].max(), '箱速不超9mps': air[:, 8].max() <= 9.,
            '单机水平峰速20Hz_mps': xy, '上升峰速20Hz_mps': up, '下降峰速20Hz_mps': down,
            '单机速度抽样合规20Hz': xy <= 20. and up <= 5. and down <= 3.,
            '空中末3秒位置峰值_m': pos, '空中末3秒完整姿态峰值_deg': angle,
            '空中末3秒速度峰值_mps': speed, '空中末3秒三项达标': pos <= .1 and angle <= 5. and speed <= .05}


def main(output):
    _, ref = reference_samples()
    rows = []
    for group in ('变风场', '联合验证', '起吊分段', '分段联合验证'):
        base = REPORT/group
        runs = json.loads((base/'记录索引.json').read_text(encoding='utf-8'))['各次']
        with (base/'逐次指标.csv').open(encoding='utf-8-sig') as stream:
            for row in csv.DictReader(stream):
                seed = int(row['种子'])
                if seed == 6100:
                    continue
                arm = row.get('控制器') or row['起吊轨迹']
                key = f"{row['工况']}_{seed}_" + ('2ms_' if group == '起吊分段' else '') + arm
                record = runs[key]
                m = measure(ROOT/record['目录'], dict(record, peak=row['运输最大误差_米']), ref)
                rows.append({'批次': group, '种子': seed, '方案': arm, '原11项通过': row['通过'], **m})
    require(len(rows) == len({(r['种子'], r['方案']) for r in rows}) == 140, '批次不完整')
    with output.open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description='独立读取队友提交或本地全量物理记录，分开核对')
    cli.add_argument('--peer', action='store_true')
    cli.add_argument('--output', type=Path)
    args = cli.parse_args()
    if not (args.peer or args.output):
        cli.error('指定 --peer 或 --output')
    if args.peer:
        check_peer()
    if args.output:
        main(args.output)
