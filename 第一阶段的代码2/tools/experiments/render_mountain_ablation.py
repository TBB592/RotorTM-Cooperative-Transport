"""Export development-seed comparisons at the same transport clock, with no plant edits."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from assess_mountain_validation import (ROOT, audit, digest, read, records, reference_samples,
                                        require)
from uav_data_report import plot_font_family

LABELS = {
    'formation_matched': '固定队形',
    'wrench_matched': '动态队形',
    'sync_matched': '再对齐反馈时钟',
    'preview_matched': '再加入前馈预览',
}


def export(folders, output):
    output.mkdir(exist_ok=True, parents=True)
    mission, reference = reference_samples()
    series = {}
    summary = {}
    for folder in folders:
        cfg = json.loads(read(folder/'输入参数.json'))
        mode = cfg['起飞控制器']
        require(mode in LABELS and mode not in series, '控制器不符或重复')
        row = audit(folder, 6100, mission, reference, mode)
        require(row['通过'], '开发工况未完整通过，不能作为完整轨迹比较')
        h = records(folder, '山地连续接触原始记录.csv')
        h = h[h[:, 1] == 2]
        local = h[:, 0]-h[0, 0]
        xyz = h[:, 2:5]
        target = reference[:len(h)]
        err = np.linalg.norm(xyz-target, axis=1)
        wind = np.linalg.norm(h[:, 36:39], axis=1)
        series[mode] = np.column_stack((local, target, xyz, err, h[:, 27], wind))
        summary[mode] = {'指标': row, '目录': folder.relative_to(ROOT).as_posix(),
                         '文件SHA256': {f.name: digest(f) for f in sorted(folder.iterdir()) if f.is_file()}}
    require(series.keys() == LABELS.keys(), '四种控制器须齐全')
    (output/'开发种子复验.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2),
                                             encoding='utf-8')
    with (output/'运输采样_10Hz.csv').open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['控制器', '交接后时间_秒', *[f'箱体{kind}{axis}_米'
                         for kind in ('参考','实际') for axis in 'XYZ'],
                         '三维误差模_米', '箱体倾角_度', '风力模_牛'])
        for mode in LABELS:
            for point in series[mode][::10]:
                writer.writerow([mode, *[f'{x:.7f}' for x in point]])
    render(series, summary, output/'开发种子对照.png')


def render(series, summary, path):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt, font_manager
    from matplotlib.lines import Line2D
    from matplotlib.ticker import MultipleLocator
    colors = ['#942f12', '#b16d00', '#5067aa', '#007868']
    ink = '#162f42'
    plt.rcParams.update({'font.family': plot_font_family(font_manager), 'axes.unicode_minus': False,
                         'font.size': 11, 'text.color': ink, 'axes.labelcolor': ink,
                         'axes.spines.top': False, 'axes.spines.right': False,
                         'axes.edgecolor': '#9db0b9', 'xtick.color': ink, 'ytick.color': ink})
    fig = plt.figure(figsize=(12, 8.3), facecolor='white')
    grid = fig.add_gridspec(2, 2, left=.085, right=.967, bottom=.14, top=.80,
                            wspace=.23, hspace=.52, height_ratios=[1.1, 1.])
    top, left, right = fig.add_subplot(grid[0, :]), fig.add_subplot(grid[1, 0]), fig.add_subplot(grid[1, 1])
    fig.text(.065, .94, '同一条山地路线下的箱体跟踪误差与倾角', fontsize=20, weight='bold')
    fig.text(.066, .897, '开发种子 6100    /    MuJoCo 联合工况    /    各曲线从起吊交接时刻开始计时', color='#456277')
    legend = []
    for (mode, name), color in zip(LABELS.items(), colors):
        data = series[mode]
        t, error, angle = data[:, 0], data[:, 7], data[:, 8]
        score = summary[mode]['指标']['运输位置RMSE_米']*100.
        style = dict(color=color, lw=1.65)
        top.plot(t, error, **style)
        left.plot(t, error, **style)
        right.plot(t, angle, **style)
        legend.append(Line2D([], [], color=color, lw=3, label=f'{name}  {score:.2f} cm'))
    fig.legend(handles=legend, loc='upper left', bbox_to_anchor=(.056, .885),
               frameon=False, ncols=4, fontsize=10.5, columnspacing=1.55)
    top.set(xlim=(0, 147), ylim=(0, 1.4), ylabel='三维位置误差（米）')
    top.xaxis.set_major_locator(MultipleLocator(10))
    for ax in (top, left, right):
        ax.grid(axis='y', color='#dce4e7', lw=.7)
        ax.set_axisbelow(True)
        ax.set_xlabel('交接后时间（秒）')
    wind = series['formation_matched']
    active = wind[wind[:, 9] > 0., 0]
    top.axvspan(active[0], active[-1], color='#b9d9e9', alpha=.55, zorder=0)
    top.text(active.mean(), 1.2, '风廊', fontsize=10, ha='center')
    top.axvspan(14., 26., color='#f3e7d2', alpha=.45, zorder=0)
    top.text(27., 1.16, '首次水平加速', fontsize=10)
    left.set(xlim=(14., 26.), ylim=(0., 1.4), ylabel='三维位置误差（米）')
    right.set(xlim=(14., 26.), ylim=(0., 15.), ylabel='箱体实际倾角（度）')
    for ax, title in ((left, '首次加速  /  位置误差'), (right, '首次加速  /  载荷倾角')):
        ax.set_title(title+'（时间轴放大）', fontsize=12, loc='left', pad=10)
    fig.text(.066, .035, '图例数值为运输段 100 Hz 三维位置 RMSE。蓝色区间按固定队形的非零风载标记，实际受风时段随轨迹略有不同。',
             fontsize=10, color='#456277')
    fig.savefig(path, dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='传入四次开发种子 6100 的原始记录目录')
    parser.add_argument('output', type=Path)
    parser.add_argument('folders', nargs=4, type=Path)
    args = parser.parse_args()
    export([folder.resolve() for folder in args.folders], args.output)
