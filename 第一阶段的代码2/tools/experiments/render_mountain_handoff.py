"""Rebuild the handoff diagnosis using the short, versioned CSV excerpts alone."""
import argparse
import json
from pathlib import Path

import numpy as np

from assess_mountain_validation import matching, read, records, require
from uav_data_report import plot_font_family


ARMS = {'actuator_matched': '仅起飞匹配', 'gain_matched': '全程增益匹配',
        'formation_matched': '固定队形匹配'}


def read_window(folder):
    summary = json.loads(read(folder/'结果摘要.json'))
    time = summary['事件']['起飞交接_秒']
    h = records(folder, '山地连续接触原始记录_交接片段.csv')
    a = records(folder, '执行器请求与实际_交接片段.csv')
    matching(h[:, 0], a[:, 0], '物理时钟与执行器时钟不一致')
    require(summary['种子'] == 6100 and summary['起飞控制器'] == folder.name, '种子或控制器不符')
    i = np.flatnonzero(h[:, 1] == 2)[0]
    matching(h[i, 0], time, '交接时刻不一致')
    x, y = h[:, 0]-time, np.max(h[:, 28:31], axis=1)
    if not summary['通过']:
        last = json.loads(read(folder/'停机瞬间.json'))
        matching(last['时间_秒'], h[-1, 0]+.01, '停机记录缺帧')
        tilt = [last['各体状态'][f'uav{j}']['倾角_度'] for j in (1, 2, 3)]
        x, y = np.append(x, last['时间_秒']-time), np.append(y, max(tilt))
    return x, y, a, h[:i]


def render(folder):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt, font_manager

    data = [read_window(folder/arm) for arm in ARMS]
    require(all(np.array_equal(d[3], data[0][3]) for d in data), '交接前物理记录不一致')
    ink = '#142f44'
    colors = ('#a04116', '#5269a0', '#00776b')
    plt.rcParams.update({'font.family': plot_font_family(font_manager), 'axes.unicode_minus': False,
                         'text.color': ink, 'axes.labelcolor': ink, 'axes.edgecolor': '#9db0b9',
                         'axes.spines.right': False, 'axes.spines.top': False, 'font.size': 10.8})
    fig, (left, right) = plt.subplots(1, 2, figsize=(12.6, 5.5))
    fig.subplots_adjust(left=.086, right=.97, top=.715, bottom=.235, wspace=.25)
    fig.text(.056, .9, '起吊转入运输   /   滚转力矩与单机倾角', fontsize=19, weight='bold')
    fig.text(.056, .83, '种子 6100    /    交接时刻 25.10 秒    /    执行器时间常数 50 毫秒    /    控制周期 10 毫秒',
             color='#486174')
    t, _, a, prefix = data[0]
    i = len(prefix)
    subset = slice(i-3, i+7)
    for col, color, name, symbol in zip((16, 25, 34), colors, ('请求', '限幅后', '实际'), ('o', 's', 'D')):
        left.plot(1000*t[subset], a[subset, col], marker=symbol, markersize=4, color=color,
                  label=name+f'  {a[i, col]:.2f}', lw=1.85)
    left.axvline(0., color=ink, linewidth=1., ls='--', zorder=0)
    left.set(xlim=(-32, 62), ylim=(-1220, 1070), ylabel='3 号机滚转力矩（牛·米）',
             xlabel='距交接时刻（毫秒）')
    left.set_title('仅起飞匹配   /   交接附近的 10 个采样点', loc='left', pad=11, fontsize=12)
    left.legend(loc='lower left', fontsize=9.4, frameon=False, title='交接当帧（牛·米）', title_fontsize=9.4)
    for (time, angles, _, _), name, color in zip(data, ARMS.values(), colors):
        right.plot(time, angles, label=name, lw=2.05, color=color)
        if angles[-1] > 30.:
            right.scatter(time[-1], angles[-1], c=color, s=38, zorder=4)
            right.annotate(f'{time[-1]:.2f} s', xy=(time[-1], angles[-1]),
                           xytext=(-12, 10), textcoords='offset points', ha='center', color=color)
    right.axhline(30, color=ink, lw=1, ls='--', zorder=0)
    right.text(.025, 30.8, '30° 保护线', fontsize=10)
    right.set(ylabel='三机中最大实际倾角（度）', xlabel='距交接时刻（秒）',
              xlim=(-.10, 3.18), ylim=(0., 35.))
    right.set_title('三种控制方式   /   交接后约 3 秒', loc='left', pad=11, fontsize=12)
    right.legend(loc='upper left', bbox_to_anchor=(0., .855), fontsize=9.8, frameon=False)
    for ax in (left, right):
        ax.grid(axis='y', color='#dce4e7', linewidth=.65)
    fig.text(.056, .055, '左图放大交接时段，点间连线用于辨认采样顺序。右图圆点来自停机瞬间记录。固定队形曲线只展示窗口内数据，完整试验通过。', fontsize=10, color='#486174')
    fig.savefig(folder/'交接力矩与倾角.png', dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='从交接窗口 CSV 与停机瞬间 JSON 重建力矩、倾角对照图')
    parser.add_argument('folder', type=Path)
    render(parser.parse_args().folder)
