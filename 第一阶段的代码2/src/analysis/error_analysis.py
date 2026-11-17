"""Literature-guided, read-only diagnostics of recorded simulation errors.

No simulator state, reference or original CSV is overwritten. Tracking-error
ACF is descriptive, not a whiteness requirement on a closed-loop response.
"""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
from pathlib import Path
import csv,json,hashlib,re
import numpy as np
from scipy.stats import t as student_t

def time_weights(t):
    t=np.asarray(t,float)
    if t.ndim!=1 or len(t)<2 or not np.isfinite(t).all() or np.any(np.diff(t)<=0):
        raise ValueError('至少两个有限且严格递增的时间戳')
    d=np.diff(t);return np.r_[d[0]/2,(d[:-1]+d[1:])/2,d[-1]/2]

def error_metrics(t,error):
    w=time_weights(t);e=np.asarray(error,float)
    if e.ndim==1:e=e[:,None]
    if len(e)!=len(w) or not np.isfinite(e).all():raise ValueError('误差长度或数值无效')
    mean=np.average(e,axis=0,weights=w);norm=np.linalg.norm(e,axis=1)
    mse=float(np.average(norm**2,weights=w));var=max(0.,mse-float(mean@mean))
    order=np.argsort(norm);q=norm[order][np.searchsorted(np.cumsum(w[order]),.95*w.sum())]
    return {'样本数':len(e),'记录时长_秒':float(np.sum(w)),
            '时间加权RMSE_米':float(np.sqrt(mse)),'平均偏差XYZ_米':mean.tolist(),
            '偏差向量模_米':float(np.linalg.norm(mean)),'去均值波动RMS_米':float(np.sqrt(var)),
            '时间加权P95_米':float(q),'采样最大误差_米':float(norm.max()),
            '绝对误差积分_米秒':float(w@norm)}

def quaternion_angle(actual,desired):
    a,b=np.asarray(actual,float),np.asarray(desired,float)
    if a.shape!=b.shape or a.ndim!=2 or a.shape[1]!=4:raise ValueError('四元数需要相同N×4形状')
    na,nb=np.linalg.norm(a,axis=1),np.linalg.norm(b,axis=1)
    if not np.isfinite(a).all() or not np.isfinite(b).all() or min(na.min(),nb.min())<1e-12:raise ValueError('无效四元数')
    dot=np.abs(np.sum(a*b,axis=1)/(na*nb))
    return np.degrees(2*np.arccos(np.clip(dot,0,1)))

def paired_summary(baseline,candidate):
    a,b=np.asarray(baseline,float),np.asarray(candidate,float)
    if a.ndim!=1 or a.shape!=b.shape or len(a)<2 or not np.isfinite(np.r_[a,b]).all():raise ValueError('至少两次有效、等长的配对实验')
    d=b-a;half=float(student_t.ppf(.975,len(d)-1)*np.std(d,ddof=1)/np.sqrt(len(d)))
    return {'配对次数':len(d),'候选减基线均值':float(d.mean()),'差值95%t区间':[float(d.mean()-half),float(d.mean()+half)],
            '每对差值':d.tolist(),'说明':'以独立种子的整次实验为统计单位；小样本近似t区间，不是普适性证明。失败须另列，不补零。'}

def columns(path):
    with Path(path).open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
    return {k:np.asarray([float(r[k]) for r in rows]) for k in rows[0]} if rows else {}

def export_error_report(folder,plots=True):
    folder=Path(folder);raw=folder/'中文采样数据.csv';before=hashlib.sha256(raw.read_bytes()).hexdigest()
    c=columns(raw)
    if not c or len(c['任务时间_秒'])<2:return {'状态':'采样不足，不能分析'}
    t=c['任务时间_秒'];w=time_weights(t)
    p=np.column_stack([c['载荷实际%s_米'%a] for a in 'XYZ'])
    ref=np.column_stack([c['载荷参考%s_米'%a] for a in 'XYZ']);e=p-ref
    config=json.loads((folder/'初始参数与来源.json').read_text(encoding='utf-8')) if (folder/'初始参数与来源.json').exists() else {}
    out={'方法':'几何误差＋时间加权偏差/波动分解＋分阶段/配对诊断','误差符号':'实际减参考；控制器内部为参考减反馈',
         '全程位置':error_metrics(t,e),'末段三秒位置':error_metrics(t[t>=t[-1]-3],e[t>=t[-1]-3]),
         '原始CSV_SHA256':before,'缺少项':[],'说明':'不设自动通过门槛；统计跟踪误差不是传感器噪声，也不是模型创新。'}
    motion=config.get('任务',{}).get('运动时间_秒')
    if motion is not None:
        for label,mask in [('运输段',t<=motion),('终点保持段',t>motion)]:
            if mask.sum()>1:out[label]=error_metrics(t[mask],e[mask])
    qkeys=['载荷四元数%s_无量纲'%a for a in ['qw','qx','qy','qz']]
    if all(k in c for k in qkeys) and str(config.get('模型','')).startswith('直接调用'):
        q=np.column_stack([c[k] for k in qkeys]);qd=np.tile([1,0,0,0],(len(t),1))
        angle=quaternion_angle(q,qd)
        out['载荷SO3姿态']={'时间加权角RMSE_度':float(np.sqrt(np.average(angle**2,weights=w))),'采样最大角误差_度':float(angle.max()),'参考':'当前同步实现要求载荷单位姿态；不是仅倾角'}
    else:angle=None;out['缺少项'].append('无法确认姿态参考，未计算载荷SO3误差')
    vkeys=['载荷实际速度%s_米每秒'%a for a in 'XYZ'];vdkeys=['载荷参考速度%s_米每秒'%a for a in 'XYZ']
    along=np.full(len(t),np.nan);cross=along.copy();lagratio=None
    if all(k in c for k in vkeys+vdkeys):
        v=np.column_stack([c[k] for k in vkeys]);vd=np.column_stack([c[k] for k in vdkeys]);s=np.linalg.norm(vd,axis=1)
        out['速度误差RMSE_米每秒']=float(np.sqrt(np.average(np.sum((v-vd)**2,axis=1),weights=w)))
        mask=s>.05
        along[mask]=np.sum(e[mask]*vd[mask],axis=1)/s[mask]
        cross[mask]=np.sqrt(np.maximum(0,np.sum(e[mask]**2,axis=1)-along[mask]**2))
        out['沿轨分解']={'有效速度下限_米每秒':.05,'有效时间权重占比':float(w[mask].sum()/w.sum()),'说明':'正沿轨为超前；正交误差含竖直分量。低速方向不定义，不补零。'}
        if np.any(mask):out['沿轨分解'].update(沿轨RMS_米=float(np.sqrt(np.average(along[mask]**2,weights=w[mask]))),正交RMS_米=float(np.sqrt(np.average(cross[mask]**2,weights=w[mask]))))
        from control_candidates import historical_time_audit
        out['时间基准诊断']=historical_time_audit(t,p,v)
    # ACF only on near-uniform records. No iid confidence bands for tracking error.
    acf=None;lags=None
    if np.max(np.abs(np.diff(t)-np.median(np.diff(t))))<1e-6:
        centered=e-np.mean(e,axis=0);den=np.sum(centered**2,axis=0);maxlag=min(100,len(t)//4)
        acf=np.array([np.sum(centered[:len(t)-k]*centered[k:],axis=0)/np.where(den>1e-20,den,np.nan) for k in range(maxlag+1)])
        lags=np.arange(maxlag+1)*np.median(np.diff(t))
        out['误差时间相关性']={'一阶ACF':[(float(x) if np.isfinite(x) else None) for x in acf[1]],'解释':'描述闭环误差的持续性；跟踪误差不是白噪声创新，不据此直接判模型失效或估计置信度。'}
    else:out['缺少项'].append('采样不均匀，未直接计算等间隔ACF')
    feedback=folder/'载荷反馈与估计.csv'
    if feedback.exists():
        f=columns(feedback)
        if f and len(f['任务时间_秒'])>1:
            tf=f['任务时间_秒'];mask=tf>=0
            if mask.sum()>1:
                pf=np.column_stack([f['真实位置%s_米'%a] for a in 'XYZ'])
                for label in ['延迟测量','控制器估计']:
                    val=np.column_stack([f[label+'位置%s_米'%a] for a in 'XYZ'])
                    out[label+'误差']=error_metrics(tf[mask],(val-pf)[mask])
    else:out['缺少项'].append('没有测量/估计日志，不能分离传感器误差')
    diagpath=folder/'控制误差诊断.csv';diag=columns(diagpath) if diagpath.exists() else {}
    if diag:
        out['控制内环诊断']={k+'峰值':float(np.max(np.abs(v))) for k,v in diag.items() if any(s in k for s in ['误差_度','投影缺口','裁剪差'])}
    else:out['缺少项'].append('历史记录无各机期望姿态/期望绳向，不补造对应跟踪误差')
    with (folder/'分层误差序列.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f);writer.writerow(['任务时间_秒','位置误差X_米','位置误差Y_米','位置误差Z_米','三维位置误差_米','沿轨误差_米','正交误差_米'])
        writer.writerows(zip(t,*e.T,np.linalg.norm(e,axis=1),along,cross))
    if not plots:
        out['图片']=[]
        (folder/'分层误差分析.json').write_text(json.dumps(out,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
        assert hashlib.sha256(raw.read_bytes()).hexdigest()==before
        return out
    from matplotlib import font_manager
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    font=next(p for p in [Path('C:/Windows/Fonts/msyh.ttc'),Path('/mnt/c/Windows/Fonts/msyh.ttc')] if p.exists())
    if hasattr(font_manager.fontManager,'addfont'):font_manager.fontManager.addfont(str(font))
    else:font_manager.fontManager.ttflist.extend(font_manager.createFontList([str(font)]))
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=str(font)).get_name(),'axes.unicode_minus':False})
    pictures=[]
    def save(fig,name):
        fig.tight_layout();fig.savefig(folder/name,dpi=160);plt.close(fig);pictures.append(name)
    fig,axs=plt.subplots(2,1,figsize=(10,7))
    for i,a in enumerate('XYZ'):axs[0].plot(t,e[:,i],label=a)
    axs[0].set_ylabel('实际减参考（米）');axs[0].legend();axs[0].set_title('误差时序：正值表示对应坐标超出参考')
    m=out['全程位置'];axs[1].bar(['总RMSE','偏差向量模','去均值波动'],[m['时间加权RMSE_米'],m['偏差向量模_米'],m['去均值波动RMS_米']])
    axs[1].set_ylabel('米');axs[1].set_title('平方满足分解恒等式；去均值波动仍包含确定性动态误差')
    save(fig,'误差分析01_时序与偏差分解.png')
    fig,axs=plt.subplots(2,1,figsize=(10,6))
    axs[0].plot(t,along,label='沿轨有符号误差');axs[0].plot(t,cross,label='正交误差大小');axs[0].set_ylabel('米');axs[0].legend();axs[0].set_title('参考速度≤0.05m/s时方向不定义，留空')
    if acf is not None:
        for i,a in enumerate('XYZ'):axs[1].plot(lags,acf[:,i],label=a)
        axs[1].legend()
    axs[1].set_xlabel('滞后时间（秒）');axs[1].set_ylabel('ACF');axs[1].set_title('时间相关性仅作描述，不将采样点视为独立试验')
    save(fig,'误差分析02_沿轨分解与时间相关性.png')
    if diag:
        fig,axs=plt.subplots(2,1,figsize=(10,6));td=diag['任务时间_秒']
        for i in range(1,1+int(config.get('构型',{}).get('n',3))):
            for ax,key in [(axs[0],'姿态'),(axs[1],'绳向')]:
                k='无人机%d%s误差_度'%(i,key)
                if k in diag:ax.plot(td,diag[k],label='无人机%d'%i)
        for ax in axs:ax.set_ylabel('角误差（度）');ax.legend()
        axs[0].set_title('真实姿态相对本次实际控制器期望姿态；不是倾角')
        axs[1].set_title('实际绳向相对期望绳向；不是相对竖直摆角');axs[1].set_xlabel('任务时间（秒）')
        if config.get('NMPC设置'):
            axs[1].set_title('NMPC：实际绳向相对下一预测节点绳向，非固定平衡目标')
        save(fig,'误差分析03_各机姿态与绳向跟踪.png')
    from allocation_report import export_allocation_report
    allocation=export_allocation_report(folder)
    if allocation is not None:
        out['约束分配']=allocation
        pictures.append('约束分配诊断.png')
    from nmpc_report import export_nmpc_report
    nmpc=export_nmpc_report(folder,plots=True)
    if nmpc is not None:
        out['耦合NMPC']=nmpc
        pictures.extend(['NMPC预测与求解诊断.png','NMPC各机期望合力与执行推力.png'])
        if (folder/'NMPC各机轨迹跟踪误差.png').exists():pictures.append('NMPC各机轨迹跟踪误差.png')
    out['图片']=pictures
    (folder/'分层误差分析.json').write_text(json.dumps(out,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    (folder/'分层误差图说明.md').write_text('# 分层误差分析说明\n\n01：区分持续偏差与动态波动，三项平方满足分解；波动不等于随机噪声。\n\n02：沿轨超前/滞后、正交偏离及时间相关性。低速无方向；ACF不是控制稳定性检验。\n\n03（有诊断日志时）：真实各机姿态与实际控制器期望姿态的SO(3)角误差，实际/期望绳向夹角；不是机体倾角或绳索竖直摆角。\n\n测量/估计误差另列，不与跟踪误差混淆。所有统计仅覆盖记录窗口，缺失字段不补造。\n\n完整公式与文献见报告/协同吊运分层误差分析与控制改进报告_20261105.md。',encoding='utf-8')
    assert hashlib.sha256(raw.read_bytes()).hexdigest()==before
    return out

if __name__=='__main__':
    import sys
    print(json.dumps(export_error_report(sys.argv[1]),ensure_ascii=False))
