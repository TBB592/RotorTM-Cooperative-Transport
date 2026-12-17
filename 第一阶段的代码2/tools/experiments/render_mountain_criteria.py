"""Draw the peak-error check from the published table, without raw flight logs."""
import csv
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import project_paths
import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt
from uav_data_report import plot_font_family


def draw(folder):
    with (folder/'空中补核.csv').open(encoding='utf-8-sig') as stream:
        rows = list(csv.DictReader(stream))
    plt.rcParams.update({'font.family': plot_font_family(font_manager), 'axes.unicode_minus': False,
                         'axes.spines.right': False, 'axes.spines.top': False, 'font.size': 11})
    fig, ax = plt.subplots(figsize=(11, 5.2))
    fig.subplots_adjust(left=.23, right=.96, top=.78, bottom=.19)
    fig.text(.035, .91, '同一条 0.5 米门槛，六组山地运输记录', fontsize=19, weight='bold', color='#132e42')
    fig.text(.035, .84, '每点代表一次 MuJoCo 运输的三维位置误差峰值。纵向错开便于辨认，右列仅统计位置达标次数。')
    labels = []
    for i, (batch, arm, label) in enumerate([
            ('变风场', 'formation_matched', '6400–6429   固定队形'),
            ('变风场', 'preview_matched', '6400–6429   预览队形'),
            ('联合验证', 'preview_matched', '6600–6629   连续起吊'),
            ('起吊分段', 'direct', '6700–6709   连续起吊'),
            ('起吊分段', 'staged', '6700–6709   分段起吊'),
            ('分段联合验证', 'preview_matched', '6800–6829   分段起吊')]):
        group = [r for r in rows if (r['批次'], r['方案']) == (batch, arm)]
        labels.append(label)
        x = [float(r['运输位置峰值_m']) for r in group]
        for j, (value, row) in enumerate(zip(x, group)):
            y = i+((j*7) % len(x)/len(x)-.5)*.59
            ax.scatter(value, y, s=23, color='#007a70' if value <= .5 else '#b14820', alpha=.72)
            if row['原11项通过'] == 'False':
                ax.scatter(value, y, s=95, facecolor='none', edgecolor='#132e42')
        ax.text(1.48, i, f'{sum(v <= .5 for v in x)}/{len(x)}', ha='right', va='center')
    ax.axvline(.5, color='#b14820', linestyle='--', linewidth=1.2)
    ax.set(yticks=range(6), yticklabels=labels, xlim=(0, 1.5), ylim=(5.6, -.6),
           xlabel='运输段最大位置误差（米）')
    ax.set_xticks([0, .25, .5, .75, 1., 1.25, 1.5])
    ax.set_axisbelow(True)
    ax.grid(axis='y', color='#dce7ec')
    fig.text(.035, .036, '圈出的 6707 连续起吊满足位置要求，但因推力硬裁剪未通过原验收。不同种子批次不配对。', color='#415c70')
    fig.savefig(folder/'位置门槛.png', dpi=155)
    plt.close(fig)


if __name__ == '__main__':
    draw(Path(__file__).resolve().parents[3]/'报告/山地队形配对_20261215/双线对照')
