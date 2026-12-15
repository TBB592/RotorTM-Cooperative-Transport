"""Inspect the physical command tail after all three landing contacts are stable."""
from pathlib import Path
import argparse

import numpy as np

from assess_mountain_validation import compare_prefix, records, require
from uav_data_report import plot_font_family


def render(linear, septic, output):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt, font_manager

    paths = (linear, septic)
    histories = [records(p, '山地连续接触原始记录.csv') for p in paths]
    start = compare_prefix(*histories)
    t = histories[0][:, 0] - histories[0][start, 0]
    zero = t[np.flatnonzero(histories[0][:, 1] == 6)[0]]
    tail = t[-1]-1.
    require(abs(zero-1.5) < .011, '减推时间与设定不一致')
    output.mkdir(exist_ok=True, parents=True)
    ink = '#142f44'
    plt.rcParams.update({'font.family': plot_font_family(font_manager), 'axes.unicode_minus': False,
                         'text.color': ink, 'axes.labelcolor': ink, 'axes.edgecolor': '#9db0b9',
                         'axes.spines.right': False, 'axes.spines.top': False, 'font.size': 11})
    fig, axes = plt.subplots(1, 2, figsize=(12., 5.1))
    fig.subplots_adjust(left=.075, right=.965, bottom=.235, top=.72, wspace=.28)
    fig.text(.061, .90, '相同减推时长下的执行器残留推力', fontsize=18, weight='bold')
    fig.text(.061, .83, '计时起点为三机持续接触成立    /    实际执行器时间常数 60 ms    /    两图均取每帧三机实际推力最大值',
             color='#486174')
    for i, (folder, h, name, color) in enumerate(zip(
            paths, histories, ('线性减推', '七次平滑减推'), ('#a24418', '#00786c'))):
        actual = h[:, 24:27].max(axis=1)
        axes[0].plot(t[start:], actual[start:], color=color, lw=2.1, label=name)
        keep = (t >= zero) & (t <= 2.36)
        axes[1].semilogy(t[keep], actual[keep], color=color, lw=2.1)
        end = actual[h[:, 0] >= h[-1, 0]-1.].max()
        axes[1].text(.97, .92-.095*i, f'{name}  {end:.6f} N', transform=axes[1].transAxes,
                     color=color, ha='right', fontsize=10)
        for key in ('山地连续接触原始记录', '执行器请求与实际'):
            lines = (folder/(key+'.csv')).read_bytes().splitlines(keepends=True)
            (output/(name+'_'+key+'.csv')).write_bytes(lines[0]+b''.join(lines[start+1:]))
    axes[0].set(xlim=(0., 2.3), ylim=(0., 460.), ylabel='实际推力（牛）')
    axes[0].axvline(zero, color=ink, ls='--', lw=1.)
    axes[0].text(zero-.04, 155, '指令归零', ha='right', fontsize=10)
    axes[0].legend(loc='upper right', frameon=False)
    axes[1].set(xlim=(1.5, 2.35), ylim=(1e-7, 30.), ylabel='实际推力（牛，对数轴）')
    axes[1].axhline(.001, color=ink, ls='--', lw=1.)
    axes[1].text(1.53, .00165, '验收线 0.001 N', fontsize=10)
    for ax, title in zip(axes, ['触地后减推过程', '指令归零后（时间与纵轴放大）']):
        ax.set_title(title, fontsize=12, loc='left', pad=9)
        ax.set_xlabel('减推开始后时间（秒）')
        ax.grid(axis='y', color='#dce4e7', linewidth=.65)
        ax.axvspan(tail, t[-1], color='#c3dee8', alpha=.42, zorder=0)
    fig.text(.061, .046, '蓝色区域为末秒验收窗口的一部分。右图标注的是整个末秒的实际推力峰值。指令归零后，推力仍随执行器响应衰减。',
             fontsize=10, color='#486174')
    fig.savefig(output/'触地减推对照.png', dpi=145)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='从同种子的两次完整仿真记录生成减推对照')
    parser.add_argument('linear', type=Path)
    parser.add_argument('septic', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    render(args.linear, args.septic, args.output)
