"""Aggregate paired development screens separately from native validation."""
import pandas as pd
from centroid_report import DATA, OUT, plt
D=DATA/'筛查'


def summarize(frame,keys,seeds):
    rows=[]
    for key,g in frame.groupby(keys,sort=False):
        assert sorted(g.种子)==sorted(seeds)
        row=dict(zip(keys,key))
        row.update(组数=len(g),位置中位米=g.位置峰值米.median(),位置最差米=g.位置峰值米.max(),
                   绳向最差度=g.绳向峰值度.max(),位置超限数=(g.位置峰值米>.5).sum(),
                   绳向超限数=(g.绳向峰值度>10).sum(),角加速度超限数=(g.角加速度峰值>3).sum(),
                   最小机距米=g.最小机距米.min(),到达数=g.到达末端.sum(),筛查通过数=g.通过近似筛查.sum())
        rows.append(row)
    return pd.DataFrame(rows)


def main():
    def read(name):
        return pd.read_csv(D/(name+'.csv'))
    def save(df,name):
        df.to_csv(OUT/(name+'.csv'),encoding='utf-8-sig',index=False)
        print(name,df.round(4).to_string(index=False))
    seeds=range(7241,7251)
    a=read('十风场复核')
    assert len(a)==120
    free=a[a.进度=='各自调速']
    joint=free[free.方案=='joint']
    b=read('同步更新')
    assert b.平均指令峰值牛.max()<90.000001 and b.平均指令每步变化牛.max()<4.100001
    b=b.assign(方案='同步限速',进度='各自调速')
    save(summarize(pd.concat([a,b]),['进度','方案'],seeds),'十风场汇总')
    windows=pd.concat([joint.assign(预测步数=15,时域='原始'),
            read('延长预测窗口').assign(时域='共同延长'),read('分时域对照').assign(时域='只延长新预测')])
    save(summarize(windows,['时域','预测步数'],seeds),'预测时域对照')
    c=read('单向保护')
    subset=[7241,7246,7242,7247,7250]
    ref=free[free.种子.isin(subset)&free.方案.isin(['joint','noGuard'])]
    one=pd.concat([ref.assign(**{'65':.75,'66':4.5,'69':ref.方案.eq('joint').astype(float)}),
                   c.assign(方案='单向')])
    save(summarize(one,['方案','65','66','69'],subset),'单向保护对照')
    plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False})
    fig,axes=plt.subplots(2,1,figsize=(10,6),sharex=True,layout='constrained')
    for ax,col,limit,label in zip(axes,['位置峰值米','绳向峰值度'],[.5,10.],['位置峰值（米）','绳向峰值（度）']):
        for key,name in [('baseline','E18'),('joint','E19'),('noGuard','取消预测保护')]:
            g=free[free.方案==key].sort_values('种子')
            ax.plot(g.种子,g[col],marker='o',label=name)
        ax.axhline(limit,color='firebrick',ls='--',label='目标上限')
        ax.grid(alpha=.2)
        ax.set(ylim=(0,ax.get_ylim()[1]*1.15),ylabel=label,xticks=list(seeds))
    axes[0].legend(loc='upper center',ncol=4)
    axes[-1].set_xlabel('开发风场种子')
    fig.suptitle('各自在线调速 · 无噪声近似筛查，不能用于原生验收')
    fig.savefig(OUT/'十风场筛查.png',dpi=150)
    plt.close(fig)


if __name__=='__main__':
    main()
