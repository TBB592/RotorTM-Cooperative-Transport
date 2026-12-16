"""Re-evaluate archived trials without feeding truth into the algorithm."""
import csv
import json
import sys
import numpy as np
from margin_trials import ROOT
from reserve_report import summarize,save,matrix,read,digest,plt,BASE as E8
from local_mission import OUT,KIND,spec
from week2_report import audit as cell_audit

BASE=E8.parent/KIND
def audit(plan,index):
    if plan in ('深预留','极限预留'):
        from local_robust import spec as robust
        job=robust(plan,index)
    else:
        job=spec(plan,index)
    name=job.output_kind.split('/')[-1]
    f=next((BASE/plan/name).glob('第0001次*'))
    row,ok,traces=summarize(plan+name,f)
    info=read(f,'初始参数与来源')
    cfg=job.case_config
    ok['本批种子与完整配置']=info['研究实验配置']==cfg and row['阵风种子']==job.wind_seed and row['测量种子']==job.seed
    row['组别']=plan
    row['名称']=name
    raw=matrix(f,'执行器请求与实际')
    L=np.asarray(info['执行器模型']['逐机可用推力上限_牛'])
    ok['动力基准固定']=info['统一基准']==read(next((E8/'复验1').glob('第0001次*')),'初始参数与来源')['统一基准'] and np.allclose(L,931.95*np.array(cfg['执行器']['可用推力比例']))
    row.update(实际可用请求余量_牛=(L-raw[:,1:4]).min(),实际执行余量_牛=(L-raw[:,7:10]).min(),
               全部裁剪帧=int((abs(raw[:,1:4]-raw[:,4:7])>1.e-9).any(axis=1).sum()))
    ok['执行器上限复算']=np.allclose(raw[:,4:7],np.clip(raw[:,1:4],0,L),atol=1e-8,rtol=0)
    if '平衡分配' in cfg['未知扰动控制']:
        detail=matrix(f,'内力优化')
        ok['内力同步']=len(detail)>=len(raw) and np.allclose(detail[:len(raw),0],np.clip(raw[:,0]-2.,0.,300.),atol=1e-8,rtol=0)
        row['限速前合力矩残差分量最大值']=np.max(abs(detail[:,10:16]))
        ok['名义零空间']=row['限速前合力矩残差分量最大值']<1.e-7
        row['内部调整峰值_牛']=np.linalg.norm(detail[:,1:10].reshape(-1,3,3),axis=2).max()
        ok['内力限幅复算']=np.allclose(detail[:,19],np.minimum(detail[:,17],detail[:,18]),atol=1.e-9)
        ok['无效时零增张目标']=bool(np.all(detail[detail[:,21]==0,16]==0.))
        ok['前段变化率限制']=detail[:,22].max()<=.86*25.+1.e-6
        row['准静态余量最小_牛']=detail[:,23].min()
        row['内力限幅帧']=int((detail[:,17]>detail[:,18]+1.e-9).sum())
        row['额外内力比例峰值']=detail[:,19].max()
        request=matrix(f,'推力余量优化')
        ok['实际请求满足设计预留']=bool(np.allclose(request[:len(raw),4:7],raw[:,1:4],rtol=0,atol=1.e-8)
                and np.max(raw[:,1:4])<=931.95*(1.-cfg['未知扰动控制']['余量控制']['预留比例'])+1.e-8)
    if job.case_config['标量测力']['时延_秒']!=.04 or name.startswith(('测力','三绳','二绳')):
        sensor,*_=cell_audit(f)
        ok['时延同步']=sensor['时间对齐']
        ok['测力链']=sensor['复算通过']
    ok['复核不符项']='、'.join(k for k,v in ok.items() if k not in ('复核通过','复核不符项','工况') and not v)
    ok['复核通过']=not ok['复核不符项']
    row['复核通过']=ok['复核通过']
    row['通过']=bool(row['通过'] and ok['复核通过'] and not row['全部裁剪帧'])
    print(plan,name,row['通过'],round(row['位置峰值_米'],4),row['失败项'],row['异常'],ok['复核不符项'],flush=True)
    return row,ok


if __name__=='__main__':
    for plan in sys.argv[1:]:
        config=json.loads((OUT/(plan+'.json')).read_text(encoding='utf8'))
        rows,checks=zip(*(audit(plan,i) for i in range(len(config))))
        save(OUT/(plan+'验收.csv'),rows)
        save(OUT/(plan+'复算.csv'),checks)
        if not all(k['复核通过'] for k in checks):
            raise RuntimeError('复核未通过')
