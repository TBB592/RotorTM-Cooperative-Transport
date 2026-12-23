"""Independent post-flight vector error and scalar tension accounting."""
import argparse
import csv
import numpy as np
import centroid_report as report


def split(force,target):
    # Exact identity. The angular term remains defined even with zero tension.
    length=np.linalg.norm(force,axis=-1)
    wanted=np.linalg.norm(target,axis=-1)
    mag=(length-wanted)**2
    angle=2.*(length*wanted-(force*target).sum(axis=-1))
    assert np.min(angle)>-1.e-7
    vec=((force-target)**2).sum(axis=-1)
    np.testing.assert_allclose(mag+angle,vec,atol=1.e-7)
    return vec,mag,np.maximum(0.,angle)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--prefix',default='')
    prefix=parser.parse_args().prefix
    if prefix:
        if not prefix.isalnum():raise ValueError('批次前缀非法')
        report.OUT=report.OUT/('复核'+prefix)
    rows=[]
    height=[]
    with (report.OUT/'逐次验收.csv').open(encoding='utf-8-sig') as src:
        for row in csv.DictReader(src):
            p=report.ROOT.parent/row['原始记录']
            def read(name,cols):
                return np.loadtxt(p/(name+'.csv'),delimiter=',',encoding='utf-8-sig',skiprows=1,usecols=cols)
            f=read('挂点测力反馈',range(10))
            h=read('水平预测与绳力',[0,*range(10,19)])
            np.testing.assert_allclose(f[:,0],h[:,0]+2.,atol=1.e-7,rtol=0)
            t=h[:,0]
            force=f[:,1:].reshape(-1,3,3)
            goal=h[:,1:].reshape(-1,3,3)
            vec,mag,angle=split(force,goal)
            a=read('执行器请求与实际',range(10))
            state=read('中文采样数据',range(72))
            z=state[:,3]-state[:,6]
            j=np.argmax(abs(z))
            stop=state[j,0]
            if stop>=2.:  # No pre-peak state window for a peak at task start.
                window=(state[:,0]>stop-2.+1.e-7)&(state[:,0]<=stop)
                ctrl=(a[:,0]>stop+1.e-7)&(a[:,0]<=stop+2.+1.e-7)
                assert ctrl.sum()==200 and window.sum()==40
                iq=report.locate(a[:,0],state[window,0]+2.)
                u=state[window,18:].reshape(-1,3,18)
                cosine=1.-2.*(u[:,:,7]**2+u[:,:,8]**2)
                loss=np.sum(a[iq,7:10]*(1.-cosine),axis=1)
                height.append(dict(方案=row['方案'],种子=row['风场种子'],高度峰值时刻秒=stop,
                    高度有符号误差米=z[j],前两秒三机同时顶预算周期数=(a[ctrl,1:4].min(axis=1)>792.09999).sum(),
                    倾斜损失均值牛=loss.mean(),倾斜损失峰值牛=loss.max(),
                    竖直推力减静重均值牛=(np.sum(a[iq,7:10]*cosine,axis=1)-240.*9.81).mean()))
            delta=force-goal
            common=delta.mean(axis=1,keepdims=True)
            team=(common**2).sum(axis=-1).ravel()
            relative=((delta-common)**2).sum(axis=-1).mean(axis=1)
            np.testing.assert_allclose(vec.mean(axis=1),team+relative,atol=1.e-7)
            peak=float(row['最大误差时刻秒'])
            for name,start,end in [('全程',0.,t[-1]),('固定窗口',135.,170.),('峰值前两秒',peak-2.,peak)]:
                sel=(t>=start-1.e-7)&(t<=end+1.e-7)
                def rms(a):
                    return np.sqrt(a[sel].mean())
                rows.append(dict(方案=row['方案'],种子=row['风场种子'],时段=name,起点秒=t[sel][0],终点秒=t[sel][-1],
                    每绳矢量RMSE牛=rms(vec),标量RMSE牛=rms(mag),方向等效RMSE牛=rms(angle),
                    方向占平方误差百分比=100.*angle[sel].sum()/vec[sel].sum(),
                    合力矢量RMSE牛=3.*rms(team),差动RMSE牛=rms(relative),
                    差动占平方误差百分比=100.*relative[sel].mean()/vec[sel].mean(),
                    **{f'绳{i+1}标量RMSE牛':rms(mag[:,i]) for i in range(3)}))
    report.save('仿真绳力误差分解.csv',rows)
    report.save('高度与推力预算.csv',height)
    peaks=[r for r in rows if r['方案']=='E19' and r['时段']=='峰值前两秒']
    if len(peaks)!=4:return
    plt=report.plt
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False})
    fig,axes=plt.subplots(1,2,figsize=(11,4.1),layout='constrained')
    x=np.arange(4)
    for j,key in enumerate(('标量RMSE牛','方向等效RMSE牛')):
        axes[0].bar(x+.32*(j-.5),[r[key] for r in peaks],width=.31,label=['拉力大小','绳向等效'][j])
    axes[0].set(title='三维位置误差峰值前两秒',ylabel='逐绳均方根误差（牛）',
                xticks=x,xticklabels=[r['种子'] for r in peaks],xlabel='开发风场种子')
    for r in peaks:
        z=np.loadtxt(report.OUT/('E19_'+r['种子']+'时序.csv'),delimiter=',',skiprows=1,encoding='utf-8-sig')
        axes[1].plot(z[:,0],z[:,4],label=r['种子'])
    axes[1].axhline(-.5,color='firebrick',ls='--',label='负向界限')
    axes[1].set(xlim=(142,160),title='高度误差局部放大',xlabel='任务时间（秒）',ylabel='实际高度减参考高度（米）')
    for ax in axes:
        ax.legend(fontsize=8,ncol=2)
        ax.grid(axis='y',alpha=.2)
    fig.savefig(report.OUT/'绳力与高度.png',dpi=155)
    plt.close(fig)


if __name__=='__main__':main()
