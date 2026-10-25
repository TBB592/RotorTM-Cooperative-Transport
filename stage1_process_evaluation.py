"""Recorded process checks, independent of the legacy endpoint decision."""
import csv
import json
from pathlib import Path
import numpy as np

DEFAULT_LIMITS = {'全程位置误差_米': .05, '全程载荷倾角_度': 5., '末段时长_秒': 5.,
                  '末段位置误差_米': .03, '末段速度_米每秒': .03, '最大采样间隔_秒': .1,
                  '消息最大时差_秒': .05}


def evaluate_rows(rows, limits=None):
    limits = dict(DEFAULT_LIMITS if limits is None else limits)
    if len(rows) < 2:
        raise ValueError('过程评价至少需要两行数据')
    def col(name):
        values = np.array([float(r[name]) for r in rows])
        if not np.isfinite(values).all():
            raise ValueError('非有限数据：' + name)
        return values
    t = col('任务时间_秒')
    dt = np.diff(t)
    if np.any(dt < 0) or not np.any(dt > 0):
        raise ValueError('采样时间倒退或没有有效时间跨度')
    error = np.linalg.norm(np.column_stack([col('载荷实际%s_米' % a) - col('载荷参考%s_米' % a) for a in 'XYZ']), axis=1)
    tilt = col('载荷倾角_度')
    tail = t >= t[-1] - limits['末段时长_秒']
    coverage = t[-1] - t[0] >= limits['末段时长_秒'] and dt.max() <= limits['最大采样间隔_秒']
    duration = lambda mask: float(np.sum(dt * mask[:-1]))
    speed_names = ['载荷速度%s_米每秒' % a for a in 'XYZ']
    speed = np.linalg.norm(np.column_stack([col(n) for n in speed_names]), axis=1) if all(n in rows[0] for n in speed_names) else None
    slack_names = ['绳索%d松弛段数量' % i for i in (1, 2, 3)]
    slack = np.max(np.column_stack([col(n) for n in slack_names]), axis=1) > 0 if all(n in rows[0] for n in slack_names) else None
    ages = [np.abs(col('参考消息时差_秒'))] if '参考消息时差_秒' in rows[0] else []
    ages += [np.abs(t - col('无人机%d消息相对时间_秒' % i)) for i in (1, 2, 3) if '无人机%d消息相对时间_秒' % i in rows[0]]
    sync = bool(max(float(a.max()) for a in ages) <= limits['消息最大时差_秒']) if len(ages) == 4 else None
    return {'评价对象': '空中任务记录；不代替地面起飞评价', '采用阈值': limits,
            '记录跨度_秒': float(t[-1] - t[0]), '采样数量': len(t), '最大采样间隔_秒': float(dt.max()),
            '重复任务时间行数': int(np.count_nonzero(dt == 0)),
            '采样覆盖满足末段要求': bool(coverage), '最大位置误差_米': float(error.max()),
            '位置误差全程通过': bool(np.all(error <= limits['全程位置误差_米'])),
            '位置超限持续时间_秒': duration(error > limits['全程位置误差_米']),
            '倾角全程通过': bool(np.all(tilt <= limits['全程载荷倾角_度'])),
            '倾角超限持续时间_秒': duration(tilt > limits['全程载荷倾角_度']),
            '末段位置持续通过': bool(coverage and np.all(error[tail] <= limits['末段位置误差_米'])),
            '末段速度通过': bool(coverage and np.all(speed[tail] <= limits['末段速度_米每秒'])) if speed is not None else None,
            '全程未出现松弛': bool(not slack.any()) if slack is not None else None,
            '松弛持续时间_秒': duration(slack) if slack is not None else None,
            '消息时间差通过': sync, '推力边界通过': None, '完整安全结论': '未判定',
            '口径说明': '超限时长按左端采样保持估计；仅检查记录点，不能排除采样间峰值。推力边界与全几何碰撞未由本表验证；缺失载荷速度不以差分冒充实测。'}


def evaluate_directory(directory):
    directory = Path(directory)
    source = directory / '中文采样数据.csv'
    with source.open(encoding='utf-8-sig', newline='') as stream:
        result = evaluate_rows(list(csv.DictReader(stream)))
    (directory / '全程运输评价.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    return result


if __name__ == '__main__':
    import sys
    print(json.dumps(evaluate_directory(sys.argv[1]), ensure_ascii=False, indent=2))
