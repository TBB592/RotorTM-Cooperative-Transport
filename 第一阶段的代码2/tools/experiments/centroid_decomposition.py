"""Physical displacement accounting, based only on the post-flight state log."""
import csv
from pathlib import Path
import numpy as np
from centroid_report import OUT,ROOT,save,plt


def read(p):
    def tab(n):
        return np.loadtxt(p/(n+'.csv'),delimiter=',',encoding='utf-8-sig',skiprows=1)
    s=tab('中文采样数据')
    g=tab('绳索几何状态')
    np.testing.assert_allclose(g[:,0],s[:,0])
    u=s[:,18:].reshape(-1,3,18)[:,:,:3]
    e=s[:,1:4]-s[:,4:7]
    cm=(45*s[:,1:4]+65*u.sum(axis=1))/240.-s[:,4:7]
    # Centroid of the three symmetric mounts is half a metre above box center.
    w,x,y,z=s[:,8:12].T
    mount=-.5*195./240.*np.c_[2*(x*z+w*y),2*(y*z-w*x),1.-2*(x*x+y*y)]
    q=g[:,1:].reshape(-1,3,6)
    lines=-65./240.*(q[:,:,:3]*q[:,:,3:4]).sum(axis=1)
    residual=e-cm-mount-lines
    if abs(residual).max()>1.e-4:raise ValueError(abs(residual).max())
    return s[:,0],e,cm,mount,lines


def main():
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument("--prefix",default="")
    prefix=parser.parse_args().prefix
    if prefix and not prefix.isalnum():raise ValueError("批次前缀无效")
    global OUT
    if prefix:OUT=OUT/("复核"+prefix)
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False})
    fig,axs=plt.subplots(2,4,figsize=(16,7.3),layout='constrained')
    rows=[]
    entries=list(csv.DictReader((OUT/'逐次验收.csv').open(encoding='utf-8-sig')))
    for row in entries:
        seed=int(row['风场种子'])
        group=row['方案']
        t,e,cm,arm,line=read(ROOT.parent/row['原始记录'])
        err=np.linalg.norm(e,axis=1)
        peak=np.argmax(err)
        for width in (.5,1.,2.,4.):
            j=peak-int(round(width/.05))
            if j<0:continue
            axis=e[peak]/max(err[peak],1.e-9)
            for k,a in enumerate([*np.eye(3),axis]):
                delta=[float(a@(v[peak]-v[j])) for v in (e,cm,arm,line)]
                rows.append(dict(方案=group,种子=seed,峰值秒=t[peak],前溯秒=width,
                    方向=['X','Y','Z','峰值单位方向'][k],起点投影米=a@e[j],总误差增量米=delta[0],
                    系统质心相对参考增量米=delta[1],吊点旋转贡献米=delta[2],吊绳投影贡献米=delta[3],
                    分解残差米=delta[0]-sum(delta[1:])))
        if group!='E19':continue
        col=(7241,7246,7242,7247).index(seed)
        mask=(t>=t[peak]-2.)&(t<=t[peak]+1.)
        for i in range(2):
            ax=axs[i,col]
            for v,label in zip((e,cm,arm+line),('载荷误差变化','质心相对参考变化','载荷相对质心变化')):
                ax.plot(t[mask],v[mask,i]-v[mask,i][0],label=label)
            ax.axvline(t[peak],ls=':',color='gray')
            ax.set(title=f'风场 {seed} · {"XY"[i]} 方向',xlabel='任务时间（秒）',ylabel='相对窗口起点的变化（米）')
            ax.legend(fontsize=8)
            ax.grid(alpha=.2)
    save('峰值位移分解.csv',rows)
    if len(entries)>=12:
        fig.suptitle('E19 位置峰值附近的位移分解 · 竖线为峰值时刻，纵轴为变化量')
        fig.savefig(OUT/'峰值位移分解.png',dpi=150)
    plt.close(fig)


if __name__=='__main__':main()
