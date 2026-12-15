"""Draw every completed paired comparison from its audited CSV, without smoothing."""
import argparse
import csv
from pathlib import Path

import numpy as np

from run_mountain_comparisons import DESIGNS, PAIRS
from uav_data_report import plot_font_family

PANELS = [
    ('运输位置RMSE_米', 100., '运输段三维位置 RMSE（厘米）'),
    ('箱体峰值倾角_度', 1., '箱体峰值倾角（度）'),
    ('推力余量_牛', 1., '单机最小推力余量（牛）'),
    ('末秒最大水平误差_米', 1000., '交付末秒最大水平误差（毫米）'),
]


def paired_rows(path):
    seeds, _ = DESIGNS['holdout']
    with path.open(encoding='utf-8-sig') as stream:
        data = list(csv.DictReader(stream))
    lookup = {(int(row['种子']), row['控制器']): row for row in data}
    if (len(lookup) != len(data) or set(lookup) != {(n, c) for n in seeds for c in PAIRS}
            or any(r['工况'] != 'wind' or r['通过'] not in ('True', 'False') for r in data)):
        raise ValueError('需要完整且不重复的变风场配对数据')
    complete = [n for n in seeds if all(lookup[n, c]['通过'] == 'True' for c in PAIRS)]
    if not complete:
        raise ValueError('没有双方通过的完整配对')
    return seeds, complete, lookup


def draw(folder):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt, font_manager
    from matplotlib.lines import Line2D
    from matplotlib.ticker import MaxNLocator

    seeds, complete, lookup = paired_rows(folder/'逐次指标.csv')
    colors = ('#a24418', '#00786c')
    ink = '#142f44'
    plt.rcParams.update({'font.family': plot_font_family(font_manager), 'text.color': ink,
                         'axes.labelcolor': ink, 'axes.unicode_minus': False,
                         'xtick.color': ink, 'ytick.color': ink, 'font.size': 10,
                         'axes.spines.right': False, 'axes.spines.top': False,
                         'axes.edgecolor': '#afc1c5'})
    fig, axes = plt.subplots(2, 2, figsize=(12.6, 7.6))
    fig.subplots_adjust(left=.07, bottom=.145, top=.79, right=.967, hspace=.45, wspace=.18)
    fig.text(.055, .932, '三机山地运输   /   变风场配对验证', fontsize=20, weight='bold')
    fig.text(.056, .882, f'{len(complete)} / {len(seeds)} 组双方均通过    ·    同一列使用相同的反馈噪声种子与阵风函数',
             fontsize=11, color='#466477')
    legend = [Line2D([], [], color=colors[i], marker='os'[i], linestyle='', markersize=7,
                     label=label) for i, label in enumerate(('固定张开队形', '动态队形与水平前馈预览'))]
    fig.legend(handles=legend, frameon=False, ncols=2, loc='upper right', bbox_to_anchor=(.97,.956))
    for i, (ax, (key, scale, title)) in enumerate(zip(axes.flat, PANELS)):
        values = np.array([[float(lookup[n, c][key])*scale for n in complete] for c in PAIRS])
        if not np.isfinite(values).all():
            raise ValueError('指标有非有限值')
        ax.set_title(title, loc='left', fontsize=12, pad=10)
        ax.grid(axis='y', lw=.75, color='#e0e9ec')
        ax.set_axisbelow(True)
        ax.vlines(complete, values[0], values[1], color='#bccacf', lw=1., zorder=2)
        for k, series in enumerate(values):
            ax.scatter(complete, series, marker='os'[k], color=colors[k], s=21, zorder=3)
        ax.set_xlim(seeds[0]-.8, seeds[-1]+.8)
        ax.set_ylim(min(0., values.min()*1.1), max(.01, values.max()*1.1))
        ax.set_xticks([*seeds[::5], seeds[-1]])
        ax.yaxis.set_major_locator(MaxNLocator(5))
        ax.tick_params(labelsize=9)
        if i >= 2:
            ax.set_xlabel('反馈种子')
    fig.text(.056,.034, '每个点为一次完整仿真。连线只连接同一种子的两种方法。推力余量按 931.95 牛预算减去全程最大单机推力请求计算。',
             fontsize=10, color='#466477')
    fig.savefig(folder/'变风场配对.png', dpi=155)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='从已复核的 holdout 目录绘制配对指标')
    parser.add_argument('folder', type=Path)
    draw(parser.parse_args().folder)
