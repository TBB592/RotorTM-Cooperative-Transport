"""Development-only aggregate. No 30-seed final holdout is loaded."""
import csv
from collections import Counter

import numpy as np
from horizon_report import save,DATA,OUT,plt


def main():
    d=DATA/'筛查'
    OUT.mkdir(exist_ok=True,parents=True)
    def read(name):
        with (d/(name+'.csv')).open(encoding='utf-8-sig') as f:
            return list(csv.DictReader(f))
    records=read('十风场复核')
    lookup={(r['进度'],r['方案'],int(r['种子'])):r for r in records}
    assert len(lookup)==len(records)==100
    names={'baseline':'E17','joint':'E18','noPlan':'关闭预测与快速修正','noPulse':'关闭快速修正','noReserve':'关闭新增支撑保护'}
    summary=[]
    seeds=list(range(7241,7251))
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False})
    fig,axes=plt.subplots(2,2,figsize=(13,7.6),layout='constrained')
    for col,clock in enumerate(('各自调速','同进度')):
        for mode,title in names.items():
            group=[lookup[clock,mode,i] for i in seeds]
            def values(key):
                return np.array([float(r[key]) for r in group])
            position=values('位置峰值米')
            rope=values('绳向峰值度')
            moment=values('角加速度峰值')
            height=values('Z峰值')
            finish=values('到达末端')
            summary.append(dict(调速=clock,方案=title,样本数=len(group),
                到达末端次数=int(sum(finish)),通过近似筛查次数=int(sum(values('通过近似筛查'))),
                位置峰值中位米=np.median(position),位置峰值最差米=position.max(),
                绳向峰值中位度=np.median(rope),绳向峰值最差度=rope.max(),
                绳向超限次数=int(sum(rope>10)),角加速度超预算次数=int(sum(moment>3.)),
                高度峰值中位米=np.median(height),高度大于半米次数=int(sum(height>.5))))
            if mode not in ('joint','baseline'):continue
            for ax,y in zip(axes[:,col],(position,rope)):
                ax.plot(seeds,y,'o-',lw=1.5,color='#036c82' if mode=='joint' else '#c46132',label=title)
        for ax,lim,title in zip(axes[:,col],(.5,10.),('位置峰值（米）','绳向峰值（度）')):
            ax.axhline(lim,lw=1.,color='firebrick',ls='--')
            ax.set(title=clock+' · '+title,xlabel='开发风场种子',xticks=seeds)
            ax.legend(loc='upper left',ncol=2)
            ax.grid(alpha=.2)
    for row in axes:
        high=max(ax.get_ylim()[1] for ax in row)
        for ax in row:ax.set_ylim(0.,high*1.17)
    fig.suptitle('近似双边紧绳模型 · 同进度采用 E18 的进度记录 · 不能作为原生验收')
    fig.savefig(OUT/'十风场开发对照.png',dpi=155)
    plt.close(fig)
    save('十风场统计.csv',summary)
    save('十风场明细.csv',records)
    overview=[]
    for name in ('预测时域','方向平衡','支撑反馈','速度对比','同步支撑','全程复核','脉冲分量','稳态分离','冲量代价','候选全程','中间时域','风险切换','双段冲量'):
        a=read(name)
        times=Counter(r['17'] for r in a)
        assert len(times)==1
        overview.append(dict(批次=name,类型='局部筛查' if float(a[0]['17'])>0 else '全程筛查',
                              记录数=len(a),最小位置峰值米=min(float(r['位置峰值米']) for r in a),
                              位置合格记录数=sum(float(r['位置峰值米'])<=.5 for r in a),
                              绳向合格记录数=sum(float(r['绳向峰值度'])<=10 for r in a)))
    save('开发批次索引.csv',overview)


if __name__=='__main__':main()
