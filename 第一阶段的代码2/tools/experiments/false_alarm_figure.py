"""Plot paired counterfactuals at like-for-like reference X coordinates."""
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
import project_paths
from blind_report import DATA,REPORT,digest


def draw(run):
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','Noto Sans CJK SC'],
                         'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False})
    fig,axs=plt.subplots(2,1,figsize=(10.4,6.4),sharex=True,constrained_layout=True)
    for ax,root,seq,title in [(axs[0],DATA.parent/'分部气动',1,'原风区预瞄'),
                               (axs[1],DATA,run,'测量反馈候选 E  ·  第 %d 轮'%run)]:
        folders=[next((root/case).glob('第%04d次*'%seq)) for case in ('静风','静风同预瞄' if seq==1 and root!=DATA else '误报')]
        identical=digest(folders[0]/'执行器请求与实际.csv')==digest(folders[1]/'执行器请求与实际.csv')
        for k,folder in enumerate(folders):
            x=np.loadtxt(folder/'中文采样数据.csv',delimiter=',',skiprows=1)
            err=np.linalg.norm(x[:,1:4]-x[:,4:7],axis=1)
            label=['预报为零','虚报 6.3 m/s'][k]+'    峰值 %.3f m'%err.max()
            ax.plot(x[:,4],err,color=['#114467','#d66532'][k],linewidth=[2.5,1.55][k],
                    label=label,linestyle=['-','--'][k])
        ax.axhline(.5,ls=':',color='#737982')
        ax.text(340,.54,'验收线 0.50 m',ha='right',color='#737982')
        ax.set_title(title+'    |    '+('两次执行文件完全相同' if identical else '预报改变了执行请求'),loc='left')
        ax.set_ylim(0,2.05)
        ax.set_ylabel('载荷位置误差 (m)')
        ax.grid(alpha=.13)
        ax.legend(frameon=False,loc='upper left')
    axs[-1].set_xlabel('参考路线 X 坐标 (m)    两组均为实际静风，保留运动阻力。不同控制器的时间分配不同。')
    fig.suptitle('错误横风预报对同一山地运输任务的影响',fontsize=16)
    fig.savefig(REPORT/('第%04d次'%run)/'误报核对.png',dpi=160)
    plt.close(fig)


if __name__=='__main__':
    for arg in sys.argv[1:]:
        draw(int(arg))
