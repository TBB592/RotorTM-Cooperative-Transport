"""Postflight report only. Keep all failed and truncated development windows."""
import sys,csv,json
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
from joint_segment import DATA,OUT,ROOT
from accept_trial import digest
from plan_grade_report import save,meta,table
import accept_report
from accept_events import timeline
import numpy as np

def segments():
    rows=[]
    for file in sorted(DATA.glob('*/*/区间结果.json')):
        p=file.parent
        r=meta(p,'区间结果')
        cfg=meta(p,'配对')
        x=table(p,'区间')
        assert np.isclose(x[0,0],127.)
        np.testing.assert_allclose([x[:,1].max(),x[:,2].max(),x[:,3].min()],[r['位置峰值米'],r['绳向峰值度'],r['最小机距米']])
        ok=not r['停止'] and abs(r['末时刻']-161.)<1e-5 and r['位置峰值米']<=.5 and r['绳向峰值度']<=10. and r['最小机距米']>4.5 and r['载荷倾角度']<=45.
        rows.append(dict(批次=p.parent.name.split('测')[0],测量种子=cfg['测量种子'],短段部分门槛=ok,**r,原始记录=p.relative_to(ROOT.parent).as_posix()))
    save(OUT/'开发短段全部.csv',rows)

def runs():
    from plan_force_balance import model_for_d
    _,model=model_for_d()
    rows=[];events=[]
    for f in sorted(DATA.glob('*/*/验收设置.json')):
        p=f.parent
        cfg=meta(p,'验收设置')
        assert digest(p/'反馈与请求.npz')==cfg['输入输出摘要']
        row=accept_report.score(p,model)
        case=ROOT.parent/row['原始记录']
        m=table(case,'预张与几何反馈')
        np.testing.assert_allclose(m[:,6:],row['控制上限牛'],atol=1.e-7,rtol=0.)
        assert m[:,3:6].min()>.5
        internal=table(case,'内力优化')
        assert np.all(internal[:,19]<=internal[:,18]+1.e-8)
        row['几何反馈累计秒']=np.sum(m[:,2]>.01)*.01
        row['控制模块']=cfg['控制模块']
        row['推力请求占用预算秒']=np.any(table(case,'执行器请求与实际')[:,1:4]>=row['控制上限牛']-1.e-6,axis=1).sum()*.01
        audit=table(case,'联合分配')
        log=table(case,'执行器请求与实际')
        np.testing.assert_allclose(audit[:len(log),10:13],log[:,1:4],atol=1.e-7,rtol=0.)
        np.testing.assert_allclose(audit[:,13:],row['控制上限牛'],atol=1.e-7,rtol=0.)
        row['预测最小机距米']=np.nanmin(audit[:,2])
        row['联合支撑请求峰值牛']=np.abs(audit[:,5]).max()
        row['平均最小物理请求余量牛']=np.min(np.array(meta(case,'初始参数与来源')['执行器模型']['逐机可用推力上限_牛'])-log[:,1:4],axis=1).mean()
        row['联合误差最大牛']=abs(audit[:len(log),10:13]-log[:,1:4]).max()
        row['最低仿真拉力合格']=row['最低拉力牛']>.5
        row['轨迹约束通过']=bool(row['轨迹约束通过'] and row['最低仿真拉力合格'])

        row['控制段最长毫秒']=float(table(case,'未知扰动反馈',[26]).max()*1000)
        rows.append(row)
        events.append(timeline(row))
        print(row['风场'],row['轨迹约束通过'],row['位置峰值米'],row['绳向峰值度'],flush=True)
    if rows:
        save(OUT/'原生验收.csv',rows)
        save(OUT/'事件顺序.csv',events)
        from plan_grade_report import first_time,initial,clipping,ratios,GRADES,paired_prefix
        limits=[]
        for r in rows:
            if r['实际档位']!=100:continue
            log=table(ROOT.parent/r['原始记录'],'执行器请求与实际')
            assert np.max(initial(log))<931.95*.85
            for level,i in GRADES:
                cap=np.array(ratios(level,i))*931.95
                hit=first_time(log[:,0]-2.,clipping(log,cap))
                matched=[z for z in rows if z['风场']==r['风场'] and z['实际档位']==level and z['机号']==i]
                steps=None
                if matched:
                    other=table(ROOT.parent/matched[0]['原始记录'],'执行器请求与实际')
                    steps=paired_prefix(other,log,cap)
                limits.append(dict(风场=r['风场'],剩余百分比=level,物理机号=i,记录内会触限=hit is not None,首次触限秒=hit,复跑前缀相同周期=steps))
        if limits:save(OUT/'首触限筛查.csv',limits)
    return rows

if __name__=='__main__':
    segments()
    if len(sys.argv)==1:runs()
