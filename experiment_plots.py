#!/usr/bin/env python3
"""Plot recorded circle data without changing or resampling its values."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def read_plot_data(path):
    with Path(path).open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        rows = list(reader)
        fields = reader.fieldnames or []
    required = ['任务时间_秒', '载荷倾角_度']
    required += ['载荷%s%s_米' % (kind, axis) for kind in ['实际', '参考'] for axis in 'XYZ']
    missing = [name for name in required if name not in fields]
    if missing or not rows:
        raise ValueError('缺少必要字段：%s；记录行数：%d' % ('、'.join(missing), len(rows)))
    columns = {}
    for name in fields:
        try:
            columns[name] = np.asarray([float(row[name]) for row in rows])
        except (ValueError, TypeError) as exc:
            raise ValueError('字段含空值或非数值：' + name) from exc
        if not np.isfinite(columns[name]).all():
            raise ValueError('字段含非有限数值：' + name)
    time = columns['任务时间_秒']
    if len(time) > 1 and np.any(np.diff(time) < 0):
        raise ValueError('任务时间倒退，停止绘图以避免误导')
    actual = np.column_stack([columns['载荷实际%s_米' % a] for a in 'XYZ'])
    desired = np.column_stack([columns['载荷参考%s_米' % a] for a in 'XYZ'])
    return dict(columns=columns, time=time, actual=actual, desired=desired,
                error=np.linalg.norm(actual - desired, axis=1))


def generate_plots(directory):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    fonts = [Path('C:/Windows/Fonts/msyh.ttc'), Path('/mnt/c/Windows/Fonts/msyh.ttc'),
             Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')]
    font = next((p for p in fonts if p.exists()), None)
    if font is None:
        raise RuntimeError('没有可用中文字体，未生成可能缺字的图片')
    if hasattr(font_manager.fontManager, 'addfont'):
        font_manager.fontManager.addfont(str(font))
    else:
        # ROS Noetic's older Matplotlib predates FontManager.addfont.
        font_manager.fontManager.ttflist.extend(font_manager.createFontList([str(font)]))
    plt.rcParams.update({'font.family': font_manager.FontProperties(fname=str(font)).get_name(),
                         'axes.unicode_minus': False, 'font.size': 10})
    directory = Path(directory)
    source = directory / '中文采样数据.csv'
    data = read_plot_data(source)
    c, t, actual, desired = [data[k] for k in ['columns', 'time', 'actual', 'desired']]
    made, skipped = [], []

    def save(fig, name, title):
        fig.suptitle(title + '\n' + directory.name + '｜数值仿真', fontsize=12)
        fig.tight_layout(rect=(0, .025, 1, .91))
        fig.text(.5, .009, '按原始采样绘制；未平滑、未插值；此记录不包含完整起飞过程', ha='center', fontsize=8)
        fig.savefig(str(directory / name), dpi=170)
        plt.close(fig)
        made.append(name)

    def style(ax, ylabel, xlabel='任务时间（秒）'):
        ax.set_xlabel(xlabel)
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=.25)

    fig, axes = plt.subplots(1, 2, figsize=(12, 5))
    axes[0].plot(desired[:, 0], desired[:, 1], '--', label='参考轨迹')
    axes[0].plot(actual[:, 0], actual[:, 1], label='实际轨迹')
    axes[0].scatter(actual[0, 0], actual[0, 1], marker='o', label='实际起点', zorder=4)
    axes[0].scatter(actual[-1, 0], actual[-1, 1], marker='x', label='实际终点', zorder=5)
    axes[0].set_aspect('equal', adjustable='datalim')
    style(axes[0], '第二轴位置（米）', '第一轴位置（米）')
    axes[0].legend()
    axes[1].plot(t, desired[:, 2], '--', label='参考高度')
    axes[1].plot(t, actual[:, 2], label='实际高度')
    style(axes[1], '载荷高度（米）')
    axes[1].legend()
    save(fig, '01_运输轨迹.png', '载荷运输轨迹与高度')

    fig, axes = plt.subplots(2, 2, figsize=(12, 7))
    for i, name in enumerate(['第一轴', '第二轴', '第三轴']):
        ax = axes.flat[i]
        ax.plot(t, desired[:, i], '--', label='参考位置')
        ax.plot(t, actual[:, i], label='实际位置')
        style(ax, name + '位置（米）')
        ax.legend()
    axes[1, 1].plot(t, data['error'] * 100, label='三维位置误差')
    axes[1, 1].set_ylim(0, max(float(data['error'].max()) * 110, .001))
    style(axes[1, 1], '误差（厘米）')
    axes[1, 1].legend()
    save(fig, '02_位置与跟踪误差.png', '三轴位置与三维跟踪误差')

    fig, ax = plt.subplots(figsize=(10, 4.5))
    ax.plot(t, c['载荷倾角_度'])
    style(ax, '载荷倾角（度）')
    save(fig, '03_载荷倾角.png', '载荷倾角（不等同于全部摆动）')

    def has(names, title):
        absent = [name for name in names if name not in c]
        if absent:
            skipped.append(title + '缺少字段：' + '、'.join(absent))
        return not absent

    names = ['绳索%d%s端拉力_牛' % (i, end) for end in ['载荷', '无人机'] for i in range(1, 4)]
    if has(names, '绳索拉力图'):
        fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        for ax, end in zip(axes, ['载荷', '无人机']):
            for i in range(1, 4):
                ax.plot(t, c['绳索%d%s端拉力_牛' % (i, end)], label='绳索%d' % i)
            style(ax, end + '端拉力（牛顿）')
            ax.legend()
        save(fig, '04_绳索拉力.png', '三根绳索两端拉力（单连接模型中两端数值可重合）')
    names = ['绳索%d%s' % (i, name) for name in ['最大应变_无量纲', '松弛段数量'] for i in range(1, 4)]
    if has(names, '应变与松弛图'):
        fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        from matplotlib.ticker import MaxNLocator
        for i in range(1, 4):
            axes[0].plot(t, c['绳索%d最大应变_无量纲' % i] * 100, label='绳索%d' % i)
            axes[1].step(t, c['绳索%d松弛段数量' % i], where='post', label='绳索%d' % i)
        style(axes[0], '最大应变（百分比）')
        style(axes[1], '松弛单元数量（个）')
        axes[1].yaxis.set_major_locator(MaxNLocator(integer=True))
        axes[1].set_ylim(-.1, max(1, max(float(c['绳索%d松弛段数量' % i].max()) for i in range(1, 4))) + .1)
        for ax in axes:
            ax.legend()
        save(fig, '05_绳索应变与松弛.png', '绳索应变与松弛单元数量')
    names = ['无人机%d速度%s_米每秒' % (i, a) for i in range(1, 4) for a in 'XYZ']
    if has(names, '无人机速度图'):
        fig, ax = plt.subplots(figsize=(10, 4.5))
        for i in range(1, 4):
            speed = np.linalg.norm(np.column_stack([c['无人机%d速度%s_米每秒' % (i, a)] for a in 'XYZ']), axis=1)
            times = c.get('无人机%d消息相对时间_秒' % i, t)
            ax.plot(times, speed, label='无人机%d' % i)
        style(ax, '速度模长（米每秒）')
        ax.legend()
        save(fig, '06_无人机速度.png', '三架无人机速度（按各机消息时间）')
    report = {'数据来源': source.name, '记录行数': len(t), '图片文件': made, '缺少字段未绘制': skipped,
              '处理方式': '原始采样；不平滑、不插值；无人机速度为三轴速度模长',
              '图片范围': '圆周任务采样，不包含完整地面起飞；不是实物测量',
              '最大位置误差_米': float(data['error'].max()),
              '采样位置均方根误差_米': float(np.sqrt(np.mean(data['error'] ** 2)))}
    (directory / '图片说明.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    error_file = directory / '图片生成失败.txt'
    if error_file.exists():
        error_file.unlink()
    return made


def save_plots_safely(directory):
    try:
        return generate_plots(directory)
    except Exception as exc:
        message = '图片生成失败，原始数据保持不变：%s: %s' % (type(exc).__name__, exc)
        (Path(directory) / '图片生成失败.txt').write_text(message, encoding='utf-8')
        print(message, flush=True)
        return []


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='为圆周任务已保存的中文采样数据生成图片')
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    print(json.dumps(generate_plots(args.directory), ensure_ascii=False))
