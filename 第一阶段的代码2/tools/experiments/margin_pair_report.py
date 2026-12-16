"""Keep the six held-out comparisons distinct from exploratory post-hoc probes."""
from margin_report import *
from margin_control_pairs import paired


def main():
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','Noto Sans CJK SC','DejaVu Sans'],
                         'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,'font.size':10})
    fig,axes=plt.subplots(3,2,figsize=(12,9),layout='constrained',sharex=True)
    rows=[]
    checks=[]
    links=[]
    with (OUT/'全航程验收.csv').open(encoding='utf-8-sig') as f:
        by_name={r['工况']:r for r in csv.DictReader(f)}
    for name in UNSEEN:
        e9=by_name[name]
        f=next((BASE/('E8'+name)).glob('第0001次*'))
        row,ok,trace=summarize('E8'+name,f)
        job=paired(name)
        info=read(f,'初始参数与来源')
        cfg=info['研究实验配置']
        ok['种子与配置']=cfg==job.case_config and row['测量种子']==job.seed and row['阵风种子']==job.wind_seed
        other=ROOT.parent/e9['原始记录']
        b=read(other,'初始参数与来源')
        ok['同源']=info['外部控制源码SHA256']==b['外部控制源码SHA256']
        from copy import deepcopy
        c=deepcopy(b['研究实验配置'])
        g=c['未知扰动控制']
        g['版本']=8
        del g['余量控制']['预留比例'],g['余量控制']['支撑权重']
        ok['仅分配层差异']=c==cfg and info['统一基准']==b['统一基准'] and info['随机种子']==b['随机种子'] and row['阵风种子']==int(e9['阵风种子'])
        row['复核通过']=all(v for k,v in ok.items() if k!='复核不符项')
        y=matrix(other,'中文采样数据',range(7))
        count=min(len(y),len(trace[0]))
        if not close(y[:count,0],trace[0][:count]):
            raise RuntimeError('时间未对齐')
        row['共同记录截至_秒']=trace[0][count-1]
        row['共同记录E8峰值_米']=trace[1][:count].max()
        row['共同记录E9峰值_米']=np.linalg.norm(y[:count,1:4]-y[:count,4:7],axis=1).max()
        ax=axes.ravel()[len(rows)]
        for folder,color,tag in [(f,'#516377','E8'),(other,'#008467','E9')]:
            data=matrix(folder,'中文采样数据',range(7))
            e=np.linalg.norm(data[:,1:4]-data[:,4:7],axis=1)
            ax.plot(data[:,0],e,lw=1.6,label=tag,color=color)
            if data[-1,0]<144:
                ax.scatter(data[-1,0],e[-1],marker='x',s=65,c=color)
        ax.axhline(.5,color='#A63728',ls='--',lw=.9)
        ax.set(xlim=(123,144),ylim=(0,1.25),title='阵风 '+str(job.wind_seed),ylabel='位置误差（米）')
        ax.grid(alpha=.14)
        checks.append(ok)
        for k in ('通过','位置峰值_米','绳向误差峰值_度','最小间距_米','异常','时间_秒','可用最小请求余量_牛'):
            row['E9'+k]=e9[k]
        rows.append(row)
        rel=Path('../..')/row['原始记录']
        links.append(f"- {name}　[E8 记录](<{rel.as_posix()}/>)　[回放](<{rel.as_posix()}/山地运输回放.html>)")
        print(name,row['通过'],round(row['位置峰值_米'],4),round(row['绳向误差峰值_度'],2),round(row['最小推力余量_牛'],2),row['异常'],row['复核通过'],flush=True)
    axes[0,0].legend(ncol=2)
    fig.suptitle('留出风廊  |  局部放大 123–144 秒，叉号为提前中止前的末次记录，虚线为 0.5 米',size=14)
    fig.supxlabel('任务时间（秒）')
    fig.savefig(OUT/'留出误差对照.png',dpi=150)
    plt.close(fig)
    save(OUT/'留出配对.csv',rows)
    save(OUT/'留出E8复核.csv',checks)
    (OUT/'E8对照回放.md').write_text('# 同一留出种子的 E8 整航程对照\n\n'+'\n'.join(links)+'\n',encoding='utf8')
    if not all(t['复核通过'] for t in rows):
        raise RuntimeError('E8 复核失败')


if __name__=='__main__':
    main()
