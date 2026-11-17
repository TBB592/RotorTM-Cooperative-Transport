"""Purpose-driven default figures from recorded data; no simulated state edits."""
from pathlib import Path
import csv,json,re,hashlib
import numpy as np

CORE_NAMES=['核心01_载荷运输路线.png','核心02_载荷位置误差.png','核心03_载荷稳定与速度.png',
            '核心04_各无人机姿态.png','核心05_各无人机推力.png','核心06_绳向与机间距.png']

def display_unit(kind):
    return {'位置误差':('毫米',1000.),'中心距离':('厘米',100.),'推力':('牛',1.)}[kind]

def columns(path):
    with Path(path).open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
    return {k:np.array([float(r[k]) for r in rows]) for k in rows[0]} if rows else {}

def read_json(p):return json.loads(p.read_text(encoding='utf-8-sig')) if p.exists() else {}

def common_range(axes,values,include=None):
    data=np.concatenate([np.asarray(v).ravel() for v in values])
    if include is not None:data=np.r_[data,include]
    lo,hi=float(data.min()),float(data.max());pad=max((hi-lo)*.12,abs(hi)*1e-5,1e-8)
    for ax in axes:ax.set_ylim(lo-pad,hi+pad)

def angles(q):
    norm=np.linalg.norm(q,axis=1)
    if np.any(norm<1e-10):raise ValueError('无效四元数')
    w,x,y,z=(q/norm[:,None]).T
    return np.degrees(np.column_stack([np.arctan2(2*(w*x+y*z),1-2*(x*x+y*y)),np.arcsin(np.clip(2*(w*y-z*x),-1,1)),np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))]))

def render_core(folder,individual=True):
    folder=Path(folder);raw=folder/'中文采样数据.csv';before=hashlib.sha256(raw.read_bytes()).hexdigest();c=columns(raw)
    manifest={'图片':[],'状态':'记录不足，未绘图','原始CSV_SHA256':before,'显示原则':'数据表SI不变，图显示换算单位；无平滑、无人为曲线偏移。'}
    if not c or len(c.get('任务时间_秒',[]))<2:
        (folder/'核心图表清单.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8');return manifest
    if any(not np.isfinite(v).all() for v in c.values()):raise ValueError('记录有非有限值，不绘制正常结果图')
    t=c['任务时间_秒']
    if np.any(np.diff(t)<=0):raise ValueError('时间须严格前进')
    config=read_json(folder/'初始参数与来源.json');result=read_json(folder/'结果摘要.json')
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    font=next(p for p in [Path('C:/Windows/Fonts/msyh.ttc'),Path('/mnt/c/Windows/Fonts/msyh.ttc')] if p.exists())
    from uav_data_report import register_plot_font
    register_plot_font(font_manager,font)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=str(font)).get_name(),'font.size':10,'axes.unicode_minus':False,'lines.linewidth':1.5})
    ids=sorted(int(re.fullmatch(r'无人机(\d+)位置X_米',k)[1]) for k in c if re.fullmatch(r'无人机(\d+)位置X_米',k))
    vector=lambda pattern:np.column_stack([c[pattern%a] for a in 'XYZ'])
    notes=[];missing=[]
    footer='原始仿真采样，非硬件测量；'+('本次有异常，仅为已记录片段' if result.get('异常') else '图表不代替任务验收')
    def save(fig,name,title,note):
        fig.suptitle(title,fontsize=13)
        for ax in fig.axes:
            ax.grid(alpha=.25)
            try:ax.ticklabel_format(axis='y',style='plain',useOffset=False)
            except AttributeError:pass
        fig.tight_layout(rect=(0,.045,1,.955));fig.text(.5,.012,footer,ha='center',fontsize=9)
        fig.savefig(folder/name,dpi=145);plt.close(fig);manifest['图片'].append(name);notes.append('## '+name+'\n\n'+note)
    required=['载荷'+s+a+'_米' for s in ['实际','参考'] for a in 'XYZ']
    if not all(k in c for k in required):raise ValueError('缺少实际/参考位置，不能绘制载荷跟踪图')
    p=vector('载荷实际%s_米');ref=vector('载荷参考%s_米');e=p-ref;norm=np.linalg.norm(e,axis=1)
    manifest['位置误差RMSE_米']=float(np.sqrt(np.mean(norm**2)))
    fig,ax=plt.subplots(figsize=(8,6.5))
    ax.plot(ref[:,0],ref[:,1],ls='--',color='black',lw=2,label='载荷参考')
    ax.plot(p[:,0],p[:,1],color='#1976a3',alpha=.85,label='载荷实际')
    selected=np.linspace(0,len(t)-1,min(13,len(t)),dtype=int)
    ax.plot(p[selected,0],p[selected,1],'o',color='#1976a3',ms=3,label='实际采样标记')
    ax.scatter(ref[0,0],ref[0,1],marker='s',c='black',s=45,label='参考起点')
    if len(t)>10:
        for k in np.linspace(1,len(t)-3,6,dtype=int):
            k2=min(k+max(1,len(t)//100),len(t)-1)
            ax.annotate('',xy=p[k2,:2],xytext=p[k,:2],arrowprops={'arrowstyle':'->','color':'#1976a3'})
    ax.set(xlabel='世界X（米）',ylabel='世界Y（米）');ax.set_aspect('equal',adjustable='datalim');ax.legend(loc='upper left',fontsize=9)
    save(fig,CORE_NAMES[0],'载荷是否沿目标路线运输','只看载荷路线与方向，避免将三机和载荷全部叠在一起。参考和实际重合时读下一张毫米误差图；两圈可重叠，圈数以参数和时间记录为准。')
    fig,axs=plt.subplots(4,1,figsize=(10,8.5),sharex=True)
    peak=max(float(np.max(abs(e))*1000),1e-6)
    for i,a in enumerate('XYZ'):
        axs[i].plot(t,1000*e[:,i],color='#1976a3');axs[i].set_ylabel(a+'误差（毫米）');axs[i].set_ylim(-1.12*peak,1.12*peak);axs[i].axhline(0,color='gray',lw=.6)
    axs[3].plot(t,1000*norm,color='#1976a3');axs[3].set(ylabel='三维误差（毫米）',xlabel='任务时间（秒）',ylim=(0,max(float(norm.max()*1120),1e-6)))
    save(fig,CORE_NAMES[1],'载荷位置误差  XYZ共用有符号纵轴尺度','实际减参考；米乘1000显示为毫米，CSV不变。XYZ共用相同纵轴，不把微小Z误差单独放大成与Y一样高；末图为三维范数。')
    speedkeys=['载荷'+s+'速度'+a+'_米每秒' for s in ['实际','参考'] for a in 'XYZ']
    if '载荷倾角_度' in c and all(k in c for k in speedkeys):
        fig,axs=plt.subplots(2,1,figsize=(10,6),sharex=True)
        axs[0].plot(t,c['载荷倾角_度'],label='载荷倾角')
        qkeys=['载荷四元数'+a+'_无量纲' for a in ['qw','qx','qy','qz']]
        if all(k in c for k in qkeys) and ('物理推进' in config or str(config.get('模型','')).startswith('直接')):
            q=np.column_stack([c[k] for k in qkeys]);q=q/np.linalg.norm(q,axis=1)[:,None]
            angle=np.degrees(2*np.arccos(np.clip(abs(q[:,0]),0,1)))
            axs[0].plot(t,angle,'--',label='完整姿态误差（单位姿态参考）')
        axs[0].set_ylabel('角度（度）');axs[0].legend(loc='upper right',fontsize=8)
        axs[1].plot(t,np.linalg.norm(vector('载荷实际速度%s_米每秒'),axis=1),label='实际速度')
        axs[1].plot(t,np.linalg.norm(vector('载荷参考速度%s_米每秒'),axis=1),'--',label='参考速度')
        axs[1].set(xlabel='任务时间（秒）',ylabel='速度（米/秒）');axs[1].legend(loc='upper right')
        save(fig,CORE_NAMES[2],'货物是否保持姿态并按要求启停','倾角和完整姿态误差不是同一量；仅在能确认当前同步程序使用单位姿态参考时画完整误差。速度读状态而非位置差分。')
    else:missing.append('缺倾角或速度列，未画载荷稳定与速度')
    attitude_ids=[i for i in ids if all('无人机%d四元数%s_无量纲'%(i,a) in c for a in ['qw','qx','qy','qz'])]
    if attitude_ids and not individual:
        fig,axs=plt.subplots(len(attitude_ids),2,figsize=(11,2.4*len(attitude_ids)+1.3),squeeze=False,sharex=True)
        allangles=[];yaw={}
        for row,i in enumerate(attitude_ids):
            a=angles(np.column_stack([c['无人机%d四元数%s_无量纲'%(i,k)] for k in ['qw','qx','qy','qz']]))
            allangles.append(a);yaw[str(i)]=float(np.max(abs(a[:,2])))
            for col,label in enumerate(['滚转','俯仰']):
                axs[row,col].plot(t,a[:,col],color=['#1976a3','#d57820','#2d8659'][row%3]);axs[row,col].set_ylabel('无人机%d\n%s（度）'%(i,label))
        for col in range(2):common_range(axs[:,col],[a[:,col] for a in allangles],include=0.)
        for ax in axs[-1]:ax.set_xlabel('任务时间（秒）')
        manifest['各机偏航绝对峰值_度']=yaw
        save(fig,CORE_NAMES[3],'各无人机姿态分开看  同列共用纵轴范围','每行一架无人机，每列一种角度，不以偏移曲线假装区别。偏航仍保留表格和数值摘要，日常不将极微小偏航放大单画；姿态异常时用按需诊断。')
    thrust_ids=[i for i in ids if '无人机%d推力指令_牛'%i in c]
    if thrust_ids and not individual:
        from profile_selection import recorded_thrust_limit
        fig,axs=plt.subplots(len(thrust_ids),1,figsize=(10,2*len(thrust_ids)+1.4),squeeze=False,sharex=True);axs=axs[:,0];forces=[];summary={}
        for row,i in enumerate(thrust_ids):
            value=c['无人机%d推力指令_牛'%i];forces.append(value)
            robotlist=config.get('参数',{}).get('mechanism',{}).get('robot_list',[])
            modelname=robotlist[i-1] if i<=len(robotlist) else None
            model=config.get('无人机参数',{}).get(modelname) or config.get('真实配置文件快照',config.get('配置文件快照',{})).get(str(modelname)+'.yaml')
            limit=recorded_thrust_limit(config,model)
            desc='最大 %.3f N'%value.max()
            if limit is not None:desc+='；上限 %.3f N；最小名义余量 %.1f%%'%(limit,100*(1-value.max()/limit))
            else:desc+='；上限未记录'
            axs[row].plot(t,value,color=['#1976a3','#d57820','#2d8659'][row%3]);axs[row].set_ylabel('无人机%d\n总推力（牛）'%i)
            axs[row].set_title(desc,fontsize=9,loc='left')
            summary[str(i)]={'推力指令最小_牛':float(value.min()),'推力指令最大_牛':float(value.max()),'记录的总推力上限_牛':limit}
        common_range(axs,forces);axs[-1].set_xlabel('任务时间（秒）');manifest['各机推力摘要']=summary
        save(fig,CORE_NAMES[4],'各机总推力指令  共用局部放大的纵轴范围','每架飞机单独画，均以牛为单位，同一纵轴范围便于比较。纵轴不从零开始，突出小幅变化；上限和余量用文字报告，避免20N上限线把10N附近变化压平。不是绳索张力，也不是电机实测。')
    from recorded_geometry import recorded_mechanism
    mechanism=recorded_mechanism(config)
    if len(ids)>1 and len(mechanism.get('rho',[]))>=max(ids) and all('载荷四元数'+a+'_无量纲' in c for a in ['qw','qx','qy','qz']):
        from scipy.spatial.transform import Rotation
        q=np.column_stack([c['载荷四元数'+a+'_无量纲'] for a in ['qx','qy','qz','qw']]);R=Rotation.from_quat(q).as_matrix()
        positions={i:vector('无人机'+str(i)+'位置%s_米') for i in ids};pairs=[(i,j) for n,i in enumerate(ids) for j in ids[n+1:]]
        nrows=max(len(ids),len(pairs));fig,axs=plt.subplots(nrows,2,figsize=(11,2.15*nrows+1.3),squeeze=False,sharex=True)
        ropeangles=[];distances=[];maxgap=0.;rope_columns={'任务时间_秒':t}
        for row,i in enumerate(ids):
            rho=np.array([mechanism['rho'][i-1][a] for a in 'xyz']);v=positions[i]-(p+np.einsum('nij,j->ni',R,rho));length=np.linalg.norm(v,axis=1)
            if np.any(length<1e-10):raise ValueError('绳索端点重合，不能计算绳向')
            a=np.degrees(np.arccos(np.clip(v[:,2]/length,-1,1)));ropeangles.append(a)
            for j,axis in enumerate('XYZ'):rope_columns['绳索%d载荷至无人机方向%s'%(i,axis)]=v[:,j]/length
            rope_columns['绳索%d端点距离_米'%i]=length
            rope_columns['绳索%d偏离竖直角_度'%i]=a
            axs[row,0].plot(t,a);axs[row,0].set_ylabel('绳索%d\n偏离竖直角（度）'%i)
            if len(mechanism.get('cable_length',[]))>=i:
                gap=length-mechanism['cable_length'][i-1];maxgap=max(maxgap,float(np.max(abs(gap))))
                rope_columns['绳索%d绳长残差_米'%i]=gap
        minimum=(config.get('NMPC设置') or {}).get('中心距离下限_米')
        for row,(i,j) in enumerate(pairs):
            val=100*np.linalg.norm(positions[i]-positions[j],axis=1);distances.append(val)
            axs[row,1].plot(t,val);axs[row,1].set_ylabel('%d号与%d号\n中心距离（厘米）'%(i,j))
            if minimum is not None:axs[row,1].axhline(100*minimum,color='#aa3333',ls='--',label='预测中心距离门槛');axs[row,1].legend(fontsize=7,loc='lower right')
        for row in range(len(ids),nrows):axs[row,0].set_visible(False)
        for row in range(len(pairs),nrows):axs[row,1].set_visible(False)
        common_range(axs[:len(ids),0],ropeangles,include=0.)
        common_range(axs[:len(pairs),1],distances,include=100*minimum if minimum is not None else None)
        for ax in axs[-1]:ax.set_xlabel('任务时间（秒）')
        manifest['最大几何绳长残差_米']=maxgap
        with (folder/'绳索几何状态.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f);w.writerow(rope_columns);w.writerows(zip(*rope_columns.values()))
        save(fig,CORE_NAMES[5],'绳索运动与编队间距  各项分开画','左列逐根绳的端点连线偏离竖直角，右列逐对飞机中心距离；同列同尺度。距离换算厘米，原表仍是米。中心距离不是桨盘间隙，松绳时端点连线不等于真实绳形。数值绳长残差仅列摘要，不画成材料弹性。')
    if individual:
        from individual_charts import export_individual
        extra=export_individual(folder,c,config,save=save)
        manifest['单机数据摘要']=extra['单机摘要']
    from corridor_charts import export_corridor
    export_corridor(folder,c,config,save)
    manifest.update(状态='已按现有字段绘制核心图',缺少项=missing)
    (folder/'核心图表清单.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
    (folder/'核心图表说明.md').write_text('# 日常核心图说明\n\n只画能回答运输效果、载荷稳定、飞机执行和队形变化的问题。旧图保留在详细记录，不补造缺失图。\n\n'+ '\n\n'.join(notes)+'\n\n数值统计见核心图表清单.json；原始表格保持SI单位。本图为采样结果，不代表高于采样频率的行为。',encoding='utf-8')
    from figure_commentary import write_commentary
    write_commentary(folder,c,config,manifest)
    assert hashlib.sha256(raw.read_bytes()).hexdigest()==before
    return manifest

def nmpc_statistics(folder):
    folder=Path(folder);d=columns(folder/'NMPC预测与求解.csv') if (folder/'NMPC预测与求解.csv').exists() else {}
    if not d:return None
    c=columns(folder/'中文采样数据.csv');cfg=read_json(folder/'初始参数与来源.json')
    h=cfg['NMPC设置']['预测步_秒'];t=d['任务时间_秒'];tc=c['任务时间_秒']
    from nmpc_report import phase_timing
    keep=(t>=0)&(t+h<=tc[-1]+1e-8)
    predicted=np.column_stack([d['下一节点预测载荷位置'+a+'_米'] for a in 'XYZ'])[keep]
    actual=np.column_stack([np.interp(t[keep]+h,tc,c['载荷实际'+a+'_米']) for a in 'XYZ'])
    err=np.linalg.norm(predicted-actual,axis=1)
    report={'有效预测对齐数':int(keep.sum()),'下一预测节点位置差RMSE_米':float(np.sqrt(np.mean(err**2))) if len(err) else None,
        '分阶段求解耗时':phase_timing(t,d['求解耗时_秒'],h),'本CSV求解次数':len(t),'规划周期_秒':h,
        '全部求解CPU最大_秒':float(d['求解耗时_秒'].max()),'全部求解CPU中位数_秒':float(np.median(d['求解耗时_秒'])),
        '超过规划周期次数':int(np.count_nonzero(d['求解耗时_秒']>h)),
        '约束原尺度最大越界_混合单位':float(d['最大约束越界'].max()),'初节点最小预测拉力_牛':float(d['初节点最小预测拉力_牛'].min()),
        '边界':'仅优化求解时间，不等于全链路实时；拉力是预测非实测。默认保留统计与原始日志，不画重复诊断图。'}
    bias=columns(folder/'NMPC扰动估计.csv') if (folder/'NMPC扰动估计.csv').exists() else {}
    if bias:report['末次估计广义力XYZ_牛']=[float(bias['估计广义力'+a+'_牛'][-1]) for a in 'XYZ']
    tracker=columns(folder/'NMPC各机轨迹跟踪.csv') if (folder/'NMPC各机轨迹跟踪.csv').exists() else {}
    if tracker:
        tt=tracker['任务时间_秒'];valid=(tt>=tc[0])&(tt<=tc[-1]);tt=tt[valid];metrics={}
        ids=sorted(int(re.fullmatch(r'无人机(\d+)NMPC参考位置X_米',k)[1]) for k in tracker if re.fullmatch(r'无人机(\d+)NMPC参考位置X_米',k))
        for i in ids:
            row={}
            for group,unit in [('位置','米'),('速度','米每秒')]:
                actual=np.column_stack([np.interp(tt,tc,c['无人机%d%s%s_%s'%(i,group,a,unit)]) for a in 'XYZ'])
                ref=np.column_stack([tracker['无人机%dNMPC参考%s%s_%s'%(i,group,a,unit)][valid] for a in 'XYZ'])
                row[group+'样本RMSE_'+unit]=float(np.sqrt(np.mean(np.sum((actual-ref)**2,axis=1))))
            metrics[str(i)]=row
        report['各机相对规划轨迹的误差']=metrics
    (folder/'NMPC诊断摘要.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    return report

def analyze_core(folder):
    folder=Path(folder);charts=render_core(folder)
    if not charts['图片']:return charts
    c=columns(folder/'中文采样数据.csv');config=read_json(folder/'初始参数与来源.json')
    result={'图片':charts['图片'],'位置RMSE_米':charts['位置误差RMSE_米'],'原始CSV_SHA256':charts['原始CSV_SHA256'],'核心图表':charts,'注意':'没有据图形判定成功，验收看运输验收.json。'}
    from upstream_analysis import record_health
    result['记录质量']=record_health(c['任务时间_秒'],c)
    if all('无人机%d四元数%s_无量纲'%(i,a) in c for i in range(1,1+len(config.get('参数',{}).get('mechanism',{}).get('robot_list',[]))) for a in ['qw','qx','qy','qz']) and config.get('参数',{}).get('mechanism',{}).get('robot_list'):
        from uav_data_report import export_uav_report
        result['无人机单机摘要']=export_uav_report(folder,c,config,plots=False)['单机统计']
    from error_analysis import export_error_report
    result['分层误差分析']=export_error_report(folder,plots=False)
    result['耦合NMPC']=nmpc_statistics(folder)
    (folder/'数据分析.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    from simple_results import publish_safely
    publish_safely(folder)
    return result
