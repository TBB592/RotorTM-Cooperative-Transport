from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path

BASE = Path(__file__).resolve().parents[2]
TEMPLATE = Path(__file__).with_name('large_transport_replay.html')
AXES = 'XYZ'
QUATERNION = ('qw', 'qx', 'qy', 'qz')
SNAPSHOT = '初始参数与来源.json'
CSV_PATH = '中文采样数据.csv'
SUMMARY = '结果摘要.json'


def _read_json(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def _values(row, headers):
    values = [float(row[h]) for h in headers]
    if not all(math.isfinite(v) for v in values):
        raise ValueError('状态和时间必须为有限数值')
    return values


def _vector(values, length):
    if not isinstance(values, (list, tuple)) or len(values) != length:
        raise ValueError('当次运行缺少正确的几何参数')
    result = [float(x) for x in values]
    if not all(math.isfinite(x) for x in result):
        raise ValueError('当次几何参数包含非有限值')
    return result


def _terrain_grid(environment, stride=8.):
    terrain = environment.get('山地')
    if not terrain:
        return []
    cx, cy = _vector(terrain['中心XY_米'], 2)
    sx, sy = _vector(terrain['尺度XY_米'], 2)
    x0, y0, _, x1, y1, _ = _vector(environment['地图范围_米'], 6)
    base, height = float(terrain['底高_米']), float(terrain['山高_米'])
    ceiling = float(terrain.get('平台高度_米', math.inf))
    nx, ny = min(70, max(1, math.ceil((x1-x0)/stride))), min(42, max(1, math.ceil((y1-y0)/stride)))
    xs = [x0 + (x1-x0)*i/nx for i in range(nx+1)]
    ys = [y0 + (y1-y0)*i/ny for i in range(ny+1)]
    return [[[x, y, min(ceiling, base+height*math.exp(-((x-cx)/sx)**2-((y-cy)/sy)**2))]
             for y in ys] for x in xs]


def load_record(folder):
    config = _read_json(folder/SNAPSHOT)
    summary = _read_json(folder/SUMMARY)
    geometry = config['真实参数组']['几何']
    effective = config.get('实际生效参数', {}).get('真实生效参数', {})
    anchors = [_vector(v, 3) for v in effective.get('吊点相对质心_米', geometry.get('吊点相对质心_米', []))]
    count = len(anchors)
    if count == 0:
        raise ValueError('当次运行缺少真实吊点坐标')
    lengths = _vector(effective.get('绳长_米', config.get('参数', {}).get('mechanism', {}).get('cable_length')), count)
    if min(lengths) <= 0:
        raise ValueError('当次运行绳长无效')
    box = _vector(geometry['箱体尺寸_米'], 3)
    uav = _vector(geometry['无人机展开尺寸_米'], 3)
    offset = _vector(geometry.get('几何中心相对质心_米', [0., 0., 0.]), 3)
    shift = _vector(effective.get('质心平移_米', [0., 0., 0.]), 3)
    if min(box+uav) <= 0:
        raise ValueError('当次机体或箱体尺寸无效')

    payload_columns = [*(f'载荷实际{a}_米' for a in AXES), *(f'载荷四元数{q}_无量纲' for q in QUATERNION)]
    bodies = [payload_columns]
    for i in range(1, count+1):
        bodies.append([*(f'无人机{i}位置{a}_米' for a in AXES), *(f'无人机{i}四元数{q}_无量纲' for q in QUATERNION)])
    frames, reference, metrics = [], [], []
    previous = -math.inf
    with (folder/CSV_PATH).open(encoding='utf-8-sig', newline='') as f:
        for row in csv.DictReader(f):
            stamp = _values(row, ['任务时间_秒'])[0]
            if stamp <= previous:
                raise ValueError('飞行记录时间须严格递增')
            previous = stamp
            frame = [stamp]
            for cols in bodies:
                pose = _values(row, cols)
                if math.hypot(*pose[3:]) < 1e-9:
                    raise ValueError('实际四元数不可为零')
                frame.extend(pose)
            frames.append(frame)
            reference.append(_values(row, [f'载荷参考{a}_米' for a in AXES]))
            if "载荷实际速度X_米每秒" in row:
                v=_values(row,[f'载荷实际速度{a}_米每秒' for a in AXES])
                metrics.append([math.hypot(*v),_values(row,['载荷倾角_度'])[0],
                                math.dist(frame[1:4],reference[-1])])
    if len(frames) < 2:
        raise ValueError('有效飞行记录不足两条')
    task = config.get('任务', {})
    env = task.get('环境', {}) or {}
    final_time = task.get('原计划总任务时间_秒', task.get('总任务时间_秒'))
    complete = bool('异常' in summary and not summary['异常'] and summary.get('完成', True)
                    and final_time is not None and frames[-1][0] + 0.1 >= float(final_time))
    acceptance=folder/'阶段统一验收.json'
    stage=_read_json(acceptance).get('通过') if acceptance.exists() else None
    sensor=config.get('实际通信反馈') or {}
    label=folder.name
    if sensor:
        lag=config['研究实验配置']['执行器']['时间常数_秒']
        label=f"非理想山地 · 通信 {1000*sensor['通信时延_秒']:.0f} ms · 执行器 {1000*lag:.0f} ms · {label}"
    air=[]
    field=env.get("廊道扰动",{}).get("区域_米")
    spec=(config.get("研究实验配置") or {}).get("全系统气动")
    if spec:
        speed=spec["风廊风速倍率"]
        if not speed:
            field=None
        label=("全程阻力 · 风廊 × "+str(speed)+" · "+label)
        with (folder/"分部气动.csv").open(encoding="utf-8-sig",newline="") as stream:
            rows={round(float(row["任务时间_秒"]),7):row for row in csv.DictReader(stream)}
        for frame in frames:
            row=rows[round(frame[0],7)]
            def norm(key,unit):
                return math.hypot(*_values(row,[key+a+unit for a in AXES]))
            air.append([norm("箱体风速","_米每秒"),norm("箱体气动力","_牛"),
                        max(norm(f"机体{i+1}气动力","_牛") for i in range(count)),
                        max(norm(f"绳{i+1}气动力","_牛") for i in range(count))])
    return {'title': label, 'air': air, 'metrics':metrics, 'stage':stage, 'frames': frames, 'reference': reference, 'complete': complete,
            'result': summary.get('异常') or ('计算完成' if complete else '记录未覆盖完整任务'),
            'anchors': anchors, 'lengths': lengths, 'box': box, 'uav': uav,
            'box_offset': [a-b for a, b in zip(offset, shift)],
            'terrain': _terrain_grid(env), 'cylinders': [_vector(v, 5) for v in env.get('圆柱障碍_米', [])],
            'wind': field,
            'record_sha256': hashlib.sha256((folder/CSV_PATH).read_bytes()).hexdigest()}


def write_replay(folder):
    data = load_record(folder)
    # Keep file names and failure messages inert even when embedded in HTML.
    payload = json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(',', ':')).replace('<', '\\u003c')
    page = TEMPLATE.read_text(encoding='utf-8').replace('%%REPLAY_DATA%%', payload, 1)
    output = folder/'山地运输回放.html'
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=folder, suffix='.tmp', delete=False) as f:
        f.write(page)
    Path(f.name).replace(output)
    return output


def latest_mountain(data_dir):
    candidates = sorted(data_dir.rglob(SUMMARY), key=lambda p: p.stat().st_mtime_ns, reverse=True)
    for summary in candidates:
        folder = summary.parent
        if not (folder/CSV_PATH).is_file() or not (folder/SNAPSHOT).is_file():
            continue
        try:
            config = _read_json(folder/SNAPSHOT)
            if '山地' in config.get('任务', {}).get('环境', {}):
                load_record(folder)
                return folder
        except (OSError, KeyError, ValueError, TypeError):
            continue
    raise ValueError('未找到带实际状态与任务快照的山地运输记录')


def open_replay(output):
    if os.name == 'nt':
        os.startfile(output)
    else:
        win = subprocess.run(['wslpath', '-w', str(output)], check=True, text=True, capture_output=True).stdout.strip()
        subprocess.Popen(['explorer.exe', win], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def make_replay(folder, launch=True):
    output = write_replay(folder)
    print('回放文件:', output, flush=True)
    if launch:
        try:
            open_replay(output)
        except (OSError, subprocess.SubprocessError) as exc:
            print(f'未自动打开浏览器，可手动打开回放文件。{exc}', file=sys.stderr)
    return output


def main():
    parser = argparse.ArgumentParser(description='从山地运输原始 CSV 制作可离线打开的回放')
    parser.add_argument('record', nargs='?', type=Path, help='单次实验目录，省略时选最近山地记录')
    parser.add_argument('--no-open', action='store_true', help='只生成 HTML')
    args = parser.parse_args()
    make_replay(args.record or latest_mountain(BASE.parent/'数据'), not args.no_open)


if __name__ == '__main__':
    main()
