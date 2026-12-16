"""Stage plots and snapshot links from accepted AND failed runs."""
import sys
import csv
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
import project_paths
from stage_audit import BASE,OUT,matrix,read,digest,BASELINE
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','Noto Sans CJK SC','DejaVu Sans'],
                     'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False})
with (OUT/'阶段记录.csv').open(encoding='utf-8-sig') as stream:
    data={row['工况']:row for row in csv.DictReader(stream)}
def folder(name):
    return ROOT.parent/data[name]['运行']


def main():
    fig,axes=plt.subplots(2,2,figsize=(12.4,7.5),height_ratios=[1.25,1],constrained_layout=True)
    for col,(left,right,seed) in enumerate([('E3标准','E4普通','6100 / 7241'),('E3复核','E4复核','6101 / 7242')]):
        ax=axes[0,col]
        for label,color,style in [(left,'#344f74','--'),(right,'#008378','-')]:
            x=matrix(folder(label),'中文采样数据')
            error=np.linalg.norm(x[:,1:4]-x[:,4:7],axis=1)
            ax.plot(x[:,0],error,style,color=color,lw=1.7,label='%s    峰值 %.3f m'%(label[:2],error.max()))
        ax.axhline(.5,ls=':',color='#b5493a',label='验收上限 0.5 m')
        ax.set(xlabel='任务时间 (s)',ylabel='载荷位置误差 (m)',xlim=(120,142),ylim=(0,1.06))
        ax.legend(loc='upper right',frameon=False,fontsize=9)
        ax.set_title('开发种子 '+seed+'    ·    受风时段局部放大',loc='left')
        ax=axes[1,col]
        power=np.loadtxt(OUT/(right+'_局部功率.csv'),delimiter=',',skiprows=1,encoding='utf-8-sig')
        ax.plot(power[:,0],power[:,1],ls='--',label='控制器瞬时预测',lw=1.4,color='#344f74')
        ax.plot(power[:,0],power[:,2],label='计入执行器滞后的局部复算',lw=1.4,color='#008378')
        ax.set(xlabel='任务时间 (s)',ylabel='误差功率增量 (W)',xlim=(120,142),ylim=(-3.7,.3))
        ax.legend(loc='lower right',frameon=False,fontsize=9)
    for ax in axes.ravel():ax.grid(alpha=.18)
    fig.suptitle('三机普通风廊    |    差动修正带来小幅改善，两组仍超过位置误差上限',size=16)
    fig.savefig(OUT/'普通风廊配对.png',dpi=150)
    plt.close(fig)
    fig,axes=plt.subplots(1,2,figsize=(11.4,4.6),constrained_layout=True)
    for ax,field,title,unit in zip(axes,['接收时刻外力RMSE_牛','位置峰值_米'],['同步窗口对估计误差的影响','同一场景下的位置跟踪结果'],['外力估计 RMSE (N)','最大位置误差 (m)']):
        names=['E3短窗','E3标准','E3长窗','G3三维']
        values=[float(data[n][field]) for n in names]
        bars=ax.bar(['标量 0.1 s','标量 0.2 s','标量 0.4 s','三维 0.2 s'],values,color=['#344f74','#344f74','#344f74','#008378'],width=.62)
        ax.bar_label(bars,fmt='%.3f',padding=4)
        ax.set_title(title,loc='left')
        ax.set_ylabel(unit)
        ax.set_ylim(0,1.16*max(values))
        if field=='位置峰值_米':ax.axhline(.5,ls='--',color='#b5493a')
    fig.suptitle('观测窗与测力方式    |    普通风廊，开发种子 6100 / 7241',size=15)
    fig.savefig(OUT/'观测窗对照.png',dpi=150)
    plt.close(fig)
    md=['# 十次仿真记录索引','','按原始运行目录保留。失败和中止试验同样列入。','','|组别|本次验收|参数和源码|结果|回放|','|---|---|---|---|---|']
    for name,item in data.items():
        f=folder(name)
        link='../../'+f.relative_to(ROOT.parent).as_posix()+'/'
        passed='通过' if item['通过']=='True' else '未通过'
        md.append(f'|{name}|{passed}|[参数]({link}初始参数与来源.json) · [快照]({link}控制源码快照)|[验收]({link}阶段统一验收.json)|[回放]({link}山地运输回放.html)|')
        if name.startswith('E4'):
            a=matrix(f,'差动阻尼',[3,4,5])
            # Post-run fix for exact zero reserve cannot affect these runs if all budgets > 0.
            assert np.min(a)>0. and np.max(a)<931.95
    for fname in ['中文采样数据.csv','执行器请求与实际.csv']:
        assert digest(BASELINE/fname)==digest(folder('E3标准')/fname)
    (OUT/'仿真目录.md').write_text('\n'.join(md)+'\n',encoding='utf8')


if __name__=='__main__':
    main()
