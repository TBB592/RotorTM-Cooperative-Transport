"""Offline-only consistency checks for the 2026-12-14 three-UAV development set."""
import csv
import json
import sys
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
import project_paths
from blind_report import evaluate,digest,read,DATA,write_replay
from mountain_profile import independent_parameters
from spread_formation import hover_configuration

BASE=DATA.parent/'阶段核验_20261214'
OUT=ROOT.parent/'报告/阶段核验_20261214'
BASELINE=next((DATA/'风廊').glob('第0003次*'))
NAMES=('E3短窗','E3标准','E3长窗','G3三维','E4静风','E4误报','E4普通','E3复核','E4复核','E4强风')


def matrix(folder,name,cols=None):
    with (folder/(name+'.csv')).open(encoding='utf-8-sig') as f:
        return np.loadtxt(f,skiprows=1,delimiter=',',usecols=cols,ndmin=2)


def write(name,rows):
    keys=list(dict.fromkeys(k for r in rows for k in r))
    with (OUT/name).open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def audit(folder):
    cfg=read(folder,'初始参数与来源')
    spec=cfg['研究实验配置']
    gate=spec['未知扰动控制']
    original=read(BASELINE,'初始参数与来源')
    rec=read(folder,'原生物理推进记录')
    baseline=cfg['统一基准']
    d=ROOT/'参数设置'
    profile=d/spec['重载基准']
    p,u=independent_parameters(profile)
    data=matrix(folder,'执行器请求与实际')
    stamp=matrix(folder,'未知扰动反馈',range(9))
    x=matrix(folder,'中文采样数据')
    checks={}
    checks['源码快照']=all(digest(folder/'控制源码快照'/k)==v for k,v in cfg['外部控制源码SHA256'].items())
    checks['上游固定']=cfg['上游源码SHA256']==original['上游源码SHA256'] and read(folder,'结果摘要')['上游源码未改变']
    checks['文件一致']=all(digest((d/'运输任务' if name=='山地圆柱运输任务.json' else profile.parent)/name)==sha
                           for name,sha in baseline['输入SHA256'].items())
    checks['参数基线']=(baseline==original['统一基准'] and cfg['实际生效参数']==original['实际生效参数']
                       and cfg['执行器模型']==original['执行器模型'] and spec['全系统气动']['绳直径_米']==.008)
    checks['物理时间']=cfg['物理积分步_秒']==.005 and abs(rec['累计推进时间_秒']-.005*rec['控制区间数'])<1e-7
    checks['控制时钟']=(cfg['控制周期_秒']==.01 and np.allclose(data[:,0],np.arange(len(data))*.01,atol=1e-8,rtol=0.)
                        and len(stamp)==len(data) and np.allclose(data[:,0],stamp[:,0]+2,atol=1.e-8,rtol=0.))
    checks['通信年龄']=np.allclose(x[:,[35,53,71]],.04,atol=1.e-8)
    checks['测力延迟']=bool(np.isnan(stamp[:4,1]).all() and np.allclose(stamp[4:,1]+.04,stamp[4:,2],atol=1.e-8,rtol=0.)
                          and np.allclose(stamp[4:,2],stamp[4:,0]+2,atol=1.e-8,rtol=0.))
    # Independently reconstruct initial static loads, then check every recorded transition.
    _,f0=hover_configuration(p.rho_vec_list,p.cable_length,p.mass,[a.mass for a in u],25.,9.81)
    initial=np.linalg.norm(f0,axis=1)
    actual=data[:,7:10]
    m=data[:,28:37]
    last=np.vstack([initial,actual[:-1]])
    mlast=np.vstack([np.zeros(9),m[:-1]])
    alpha=1-np.exp(-.01/.05)
    limits=np.array([a.maxF for a in u])
    mlim=np.array([np.diag(a.I)*3 for a in u]).ravel()
    target=np.clip(data[:,1:4],0.,limits)
    mt=np.clip(data[:,10:19],-mlim,mlim)
    checks['限幅']=np.allclose(target,data[:,4:7],rtol=0,atol=1.e-8) and np.allclose(mt,data[:,19:28],rtol=0,atol=1.e-8)
    diff=np.max(abs(actual-last-np.clip(alpha*(target-last),-30.,30.)))
    mdiff=np.max(abs(m-mlast-np.clip(alpha*(mt-mlast),-10.,10.)))
    checks['一阶响应']=max(diff,mdiff)<1.e-7
    truth=matrix(folder,'挂点测力反馈')
    if gate['组']=='G':
        ref=np.linalg.norm(truth[:-4,10:19].reshape(-1,3,3),axis=2)
        error=np.max(abs(stamp[4:,3:6]-ref))
        count=len(ref)
    else:
        # Independent scalar projection on geometry at every 50 ms stored frame.
        geom=matrix(folder,'绳索几何状态')
        ids=np.rint((geom[:,0]+2.)/.01).astype(int)
        keep=ids+4<len(stamp)
        ids=ids[keep]
        axes=geom[keep,1:].reshape(-1,3,6)[:,:,:3]
        clean=np.sum(axes*truth[ids,1:10].reshape(-1,3,3),axis=2)
        rng=np.random.default_rng(cfg['随机种子']+310000)
        noise=np.empty((len(truth),3))
        for step in range(len(truth)):
            noise[step]=rng.normal(0,.5,3)
            rng.random(3)
        error=np.max(abs(clean+noise[ids]-stamp[ids+4,3:6]))
        count=len(ids)
    checks['测力还原']=error<1.e-6
    info=dict(工况=folder.parent.name,一致性通过=bool(all(checks.values())),失败项='、'.join(k for k,v in checks.items() if not v),
              控制记录行=len(data),物理步数=rec['控制区间数'],测力复算帧数=count,测力复算最大差_牛=error,
              推力响应最大差_牛=diff,力矩响应最大差_牛米=mdiff,参数文件SHA256=digest(folder/'初始参数与来源.json'),
              测量种子=cfg['随机种子'],阵风种子=cfg['任务']['环境']['廊道扰动']['随机阵风']['种子'],观测窗_秒=gate['观测窗_秒'])
    info.update(checks)
    return info


def extra_metrics(folder):
    x=matrix(folder,'中文采样数据')
    t=x[:,0]
    e=x[:,1:4]-x[:,4:7]
    v=x[:,15:18]
    speed=np.linalg.norm(v,axis=1)
    along=np.sum(v*e,axis=1)/np.maximum(speed,1.e-8)
    cross=np.sqrt(np.maximum(0.,np.sum(e*e,axis=1)-along**2))
    env=matrix(folder,'廊道扰动与几何检查')
    logs=matrix(folder,'未知扰动反馈',[0,10,11,12])
    # Estimate used at receive time versus instantaneous true net payload air load,
    # complementary to the window-matched average in blind_report.
    force=np.stack([np.interp(logs[:,0],env[:,0],env[:,i]) for i in (1,2,3)],axis=1)
    region=(logs[:,0]>=0)&(logs[:,0]<=env[-1,0])&np.all(np.isfinite(logs[:,1:]),axis=1)
    rmse=np.sqrt(np.mean(np.sum((logs[region,1:]-force[region])**2,axis=1)))
    metrics=dict(沿程峰值_米=np.max(abs(along)),垂向于路径峰值_米=max(cross),
                 超限采样点数=int(sum(np.linalg.norm(e,axis=1)>.5)),接收时刻外力RMSE_牛=rmse)
    if (folder/'差动阻尼.csv').exists():
        a=matrix(folder,'差动阻尼',[0,2,*range(3,14)])
        u=matrix(folder,'执行器请求与实际')
        applied=a[:len(u)]
        metrics.update(修正推力峰值_牛=np.max(abs(a[:,5:8])),预测竖向残差_牛=np.max(abs(a[:,-2])),
                       预测正误差功率次数=int(sum(a[:,-1]>1.e-7)),
                       修正与最终请求最大差_牛=np.max(abs(applied[:,2:5]+applied[:,5:8]-u[:,1:4])),
                       修正非零周期数=int(sum(np.linalg.norm(a[:,5:8],axis=1)>1.e-8)))
    if '中心距离' in str(read(folder,'结果摘要').get('异常')):
        metrics['触发机距保护']=True
        metrics['保护时刻_秒']=env[-1,0]
    return metrics


def process(f):
    a=audit(f)
    row,_=evaluate(f)
    row.update(extra_metrics(f))
    row['运行']=str(f.relative_to(ROOT.parent))
    if not (f/'山地运输回放.html').exists():
        write_replay(f)
    return a,row


def build(n=1):
    OUT.mkdir(exist_ok=True,parents=True)
    records=[]
    audits=[]
    paths={}
    for name in NAMES:
        f=next((BASE/name).glob('第%04d次*'%n),None)
        if f is None or not (f/'阶段统一验收.json').is_file():
            records.append(dict(工况=name,通过=False,异常='缺少验收文件'))
            continue
        paths[name]=f
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(max_workers=3) as pool:
        for name,(a,row) in zip(paths,pool.map(process,paths.values())):
            audits.append(a)
            records.append(row)
            print(name,a['失败项'],row['通过'],row['位置峰值_米'],row['异常'],flush=True)
    write('阶段记录.csv',records)
    write('基准审计.csv',audits)
    if len(audits)!=len(NAMES) or not all(a['一致性通过'] for a in audits):
        raise RuntimeError('基准审计不完整')
    for key in ('执行器请求与实际.csv','中文采样数据.csv','挂点测力反馈.csv','分部气动.csv'):
        if digest(paths['E4静风']/key)!=digest(paths['E4误报']/key):
            raise RuntimeError('误报隔离失败 '+key)
    print('E4 误报配对的四类原始记录均相同')


if __name__=='__main__':
    build(int(sys.argv[1]) if len(sys.argv)>1 else 1)
