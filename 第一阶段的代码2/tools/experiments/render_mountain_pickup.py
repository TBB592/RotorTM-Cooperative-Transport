"""Plot the physical-step take-up records and the ten prespecified trial pairs."""
import argparse
import csv
from pathlib import Path

import numpy as np

from run_mountain_pickup_pairs import HOLDOUT, PROFILES, key
from uav_data_report import plot_font_family


def draw(folder):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt, font_manager
    from matplotlib.lines import Line2D

    with (folder/'逐次指标.csv').open(encoding='utf-8-sig') as stream:
        data = [r for r in csv.DictReader(stream) if int(r['种子']) in HOLDOUT]
    rows = {(int(r['种子']), r['起吊轨迹']): r for r in data}
    if len(rows) != len(data) or set(rows) != {(s, p) for s in HOLDOUT for p in PROFILES}:
        raise ValueError('需要完整的起吊验证配对记录')
    seeds = [s for s in HOLDOUT if all(rows[s, p].get('最大单绳张力_牛') for p in PROFILES)]
    passed = sum(all(rows[s, p]['通过'] == 'True' for p in PROFILES) for s in HOLDOUT)
    if not seeds:
        raise ValueError('没有完整起吊配对')
    colors = ('#a04116', '#00776b')
    ink = '#142f44'
    names = ('原连续起吊', '三段起吊')
    plt.rcParams.update({'font.family': plot_font_family(font_manager), 'axes.unicode_minus': False,
                         'text.color': ink, 'axes.labelcolor': ink, 'axes.edgecolor': '#9db0b9',
                         'axes.spines.right': False, 'axes.spines.top': False, 'font.size': 10.4})
    fig, axes = plt.subplots(2, 2, figsize=(12.7, 7.6))
    fig.subplots_adjust(left=.073, right=.966, top=.793, bottom=.145, wspace=.24, hspace=.47)
    fig.text(.055, .924, '起吊时绳索承力   /   24 秒参考时长不变', fontsize=19, weight='bold')
    fig.text(.055, .867, f'左上为开发种子 6100 的物理子步    /    其余三图含 {len(seeds)} 组完整起吊，双方通过全程验收 {passed}/{len(HOLDOUT)}',
             color='#486174')
    fig.legend([Line2D([], [], color=c, marker=m, linestyle='none') for c, m in zip(colors, 'os')],
               names, ncol=2, frameon=False, bbox_to_anchor=(.974, .97), loc='upper right')
    ax = axes.flat[0]
    for profile, color in zip(PROFILES, colors):
        label = key(6100, 'combined', .002, profile)
        sample = np.loadtxt(folder/'开发种子'/(label+'.csv'), delimiter=',', skiprows=1)
        force = sample[:, 1:4].max(axis=1)
        t = sample[:, 0]-sample[np.argmax(force > 0.), 0]
        ax.plot(t*1000., force/1000., lw=1.8, color=color)
    ax.set(xlabel='距各自首根绳承力的时间（毫秒）', xlim=(-20., 510.), ylim=(0., None))
    ax.set_title('三根绳中最大张力（千牛，时间放大）', fontsize=12, loc='left', pad=9)
    for ax, (metric, scale, title) in zip(axes.flat[1:], [
        ('最大单绳张力_牛', .001, '起吊段最大单绳张力（千牛）'),
        ('三绳首次承力时差_秒', 1000., '首根与末根绳开始承力的时间差（毫秒）'),
        ('起吊箱体峰值倾角_度', 1., '起吊段箱体峰值倾角（度）'),
    ]):
        values = np.array([[float(rows[seed, p][metric])*scale for seed in seeds] for p in PROFILES])
        ax.vlines(seeds, values[0], values[1], color='#b3c2ce', lw=1.1)
        for y, color, mark, profile in zip(values, colors, 'os', PROFILES):
            ax.scatter(seeds, y, marker=mark, s=29, color=color, zorder=3)
            for seed, value in zip(seeds, y):
                if rows[seed, profile]['通过'] != 'True':
                    ax.scatter(seed, value, marker='o', s=110, edgecolors=ink,
                               facecolors='none', lw=1.2, zorder=4)
        ax.set(xticks=HOLDOUT, xlim=(HOLDOUT[0]-.6, HOLDOUT[-1]+.6), ylim=(0., 1.13*values.max()),
               xlabel='反馈种子')
        ax.set_title(title, fontsize=12, loc='left', pad=9)
    for ax in axes.flat:
        ax.set_axisbelow(True)
        ax.grid(axis='y', lw=.7, color='#dce4e7')
    fig.text(.056, .032, '张力取 2 毫秒物理步求解的绳索约束力，倾角按 10 毫秒控制步记录。左上图分别以首次承力时刻为零点。圈出的点为全程未通过的试验。',
             fontsize=10, color='#486174')
    fig.savefig(folder/'分段起吊对照.png', dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='绘制开发种子起吊子步和新种子配对统计')
    parser.add_argument('folder', type=Path)
    draw(parser.parse_args().folder)
