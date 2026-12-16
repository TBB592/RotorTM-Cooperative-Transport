"""Post-run chronology only. This file is never imported by the controller."""
import numpy as np
from eq_summary import ROOT,OUT,load,save,matrix,plt


def first(t,cond):
    return float(t[cond][0]) if cond.any() else None


def inspect(r):
    path=ROOT.parent/r['原始记录']
    x=matrix(path,'中文采样数据')
    t=x[:,0]
    u=matrix(path,'推力余量优化')
    v=matrix(path,'内力优化')
    tension=matrix(path,'挂点测力反馈',range(10))
    mag=np.linalg.norm(tension[:,1:].reshape(-1,3,3),axis=2)
    s=u[:,0]
    n=min(len(s),len(tension))
    assert np.allclose(s[:n],tension[:n,0]-2.,atol=1e-8,rtol=0)
    upper=931.95*.945
    at=(u[:,4:7]>=upper-1e-7).sum(1)
    loss=np.maximum(0.,-u[:,10])
    pos=x[:,[18,19,20,36,37,38,54,55,56]].reshape(-1,3,3)
    gap=np.linalg.norm(pos-np.roll(pos,1,axis=1),axis=2).min(1)
    dist=np.linalg.norm(x[:,1:4]-x[:,4:7],axis=1)
    assert abs(gap.min()-float(r['最小间距_米']))<1.e-6
    assert abs(dist.max()-float(r['位置峰值_米']))<1.e-6
    row=dict(阵风种子=r['阵风种子'],通过=r['通过'],单机触预留秒=first(s,at>=1),
             双机触预留秒=first(s,at>=2),三机触预留秒=first(s,at>=3),倾角过15度秒=first(t,x[:,7]>15.),
             误差过半米秒=first(t,dist>.5),机距低于5点5米秒=first(t,gap<5.5),末次记录秒=t[-1],
             竖向投影损失峰值牛=loss.max(),竖向投影损失冲量牛秒=np.sum(loss[s>=0])*.01,
             双机及以上触预留时长秒=np.sum((at>=2)&(s>=0))*.01,
             最大三机投影改变量范数牛=np.linalg.norm(u[:,7:10],axis=1).max())
    return row,[(s,at),(s,loss),(tension[:,0]-2.,np.ptp(mag,axis=1)),(t,x[:,7]),(t,dist),(t,gap)]


if __name__=='__main__':
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','Noto Sans CJK SC','DejaVu Sans'],
                         'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False})
    fig,axes=plt.subplots(6,2,figsize=(12,10),sharex=True,layout='constrained')
    rows=[]
    for r in load('开发验证')+load('冻结验证'):
        row,curves=inspect(r)
        rows.append(row)
        if row['阵风种子'] not in ('8532','8536'):
            continue
        col=int(row['阵风种子']=='8536')
        for i,(ax,(t,values)) in enumerate(zip(axes[:,col],curves)):
            ax.plot(t,values,lw=1.3,color='#96352f' if col else '#007368')
            ax.set_xlim(125,143)
            ax.grid(alpha=.16)
            if i==0:
                ax.set_yticks(range(4))
            if i in (4,5):
                ax.axhline(.5 if i==4 else 4.5,color='#505c68',ls='--')
            if col:
                ax.axvline(row['误差过半米秒'],ls=':',color='#422c28')
        axes[0,col].set_title('8536　机距保护中止' if col else '8532　完成运输')
        axes[-1,col].set_xlabel('任务时间（秒）')
    for ax,label in zip(axes[:,0],['触及预留的机数','竖向支撑损失（牛）','绳间张力极差（牛）','载荷倾角（度）','位置误差（米）','最小机距（米）']):
        ax.set_ylabel(label)
    fig.suptitle('E10 局部时间线　|　两列纵轴独立，竖点线表示首次位置超差，横虚线为验收限值',fontsize=14)
    fig.savefig(OUT/'分配与失稳.png',dpi=160)
    plt.close(fig)
    save(OUT/'分配与失稳.csv',rows)
