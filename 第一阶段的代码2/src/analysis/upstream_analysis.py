
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
from profile_selection import recorded_thrust_limit
"""Analysis of recorded upstream ROS outputs; never generates physical states."""
from pathlib import Path
import csv,json,re
import numpy as np

def quaternion_rpy(q):
    q=np.asarray(q,dtype=float)
    norm=np.linalg.norm(q,axis=1)
    if not np.isfinite(q).all() or np.any(norm<1e-10):raise ValueError('无效四元数')
    w,x,y,z=(q/norm[:,None]).T
    return np.degrees(np.column_stack([np.arctan2(2*(w*x+y*z),1-2*(x*x+y*y)),np.arcsin(np.clip(2*(w*y-z*x),-1,1)),np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))]))

def record_health(t,columns):
    t=np.asarray(t,dtype=float)
    ages=[np.max(np.abs(v)) for k,v in columns.items() if '消息年龄' in k]
    forward=bool(len(t)>1 and np.isfinite(t).all() and np.all(np.diff(t)>0))
    gap=float(np.max(np.diff(t))) if len(t)>1 else None
    age=float(max(ages)) if ages else None
    frozen=False
    if all('载荷实际%s_米'%a in columns and '载荷参考%s_米'%a in columns for a in 'XYZ'):
        actual=np.column_stack([columns['载荷实际%s_米'%a] for a in 'XYZ'])
        ref=np.column_stack([columns['载荷参考%s_米'%a] for a in 'XYZ'])
        start=0
        for j in range(1,len(t)):
            if np.linalg.norm(actual[j]-actual[j-1])>1e-12:start=j
            if t[j]-t[start]>=2 and np.linalg.norm(ref[j]-ref[start])>.05:frozen=True
    return {'时间严格前进':forward,'最大采样间隔_秒':gap,'最大消息年龄绝对值_秒':age,
            '参考运动时载荷冻结':frozen,
            '记录完整性通过':bool(forward and not frozen and age is not None and np.isfinite(age) and age<=.1 and gap<=.25),
            '说明':'0.1秒异步年龄及0.25秒采样间隔为记录质量阈值，不是飞行稳定性定理'}

def analyze(directory, diagnostics=False):
    if not diagnostics:
        from core_charts import analyze_core
        return analyze_core(directory)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    fonts=[Path('C:/Windows/Fonts/msyh.ttc'),Path('/mnt/c/Windows/Fonts/msyh.ttc')]
    font=next(p for p in fonts if p.exists())
    if hasattr(font_manager.fontManager,'addfont'):font_manager.fontManager.addfont(str(font))
    else:font_manager.fontManager.ttflist.extend(font_manager.createFontList([str(font)]))
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=str(font)).get_name(),'axes.unicode_minus':False})
    folder=Path(directory)
    with (folder/'中文采样数据.csv').open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
    if not rows:raise ValueError('没有采样，不能生成结果图')
    c={k:np.array([float(r[k]) for r in rows]) for k in rows[0]}
    if any(not np.isfinite(v).all() for v in c.values()):raise ValueError('包含非有限数据，未生成正常图')
    t=c['任务时间_秒'];health=record_health(t,c)
    ids=sorted(int(re.fullmatch(r'无人机(\d+)位置X_米',k)[1]) for k in c if re.fullmatch(r'无人机(\d+)位置X_米',k))
    config=json.loads((folder/'初始参数与来源.json').read_text(encoding='utf-8'))
    made=[];notes=[]
    def save(fig,name,meaning):
        for ax in fig.axes:ax.grid(alpha=.25)
        fig.suptitle(name[:-4]+'｜仿真状态与指令，非硬件测量',fontsize=11)
        fig.tight_layout(rect=(0,.04,1,.93))
        fig.text(.5,.01,'同步物理时间；真实状态与控制器测量分开记录' if ('物理推进' in config or config.get('模型','').startswith('直接调用')) else '原始采样，无平滑或插值；不同消息异步记录',ha='center',fontsize=8)
        fig.savefig(str(folder/name),dpi=150);plt.close(fig);made.append(name);notes.append('## '+name+'\n'+meaning)
    actual=np.column_stack([c['载荷实际%s_米'%a] for a in 'XYZ'])
    desired=np.column_stack([c['载荷参考%s_米'%a] for a in 'XYZ'])
    err=actual-desired
    fig,ax=plt.subplots(figsize=(7,6));ax.plot(desired[:,0],desired[:,1],'--',label='载荷参考');ax.plot(actual[:,0],actual[:,1],label='载荷实际')
    for i in ids:ax.plot(c['无人机%d位置X_米'%i],c['无人机%d位置Y_米'%i],alpha=.6,label='无人机%d'%i)
    ax.set_aspect('equal',adjustable='datalim');ax.set_xlabel('X（米）');ax.set_ylabel('Y（米）');ax.legend()
    save(fig,'01_载荷与各机平面轨迹.png','判断系统是否沿参考路径运动，比较各机路径与载荷路径。无人机没有记录独立参考轨迹，故不画虚构的各机跟踪误差。')
    fig,axes=plt.subplots(4,1,figsize=(10,9),sharex=True)
    for j,a in enumerate('XYZ'):axes[j].plot(t,err[:,j]);axes[j].set_ylabel(a+'误差（米）')
    axes[3].plot(t,np.linalg.norm(err,axis=1));axes[3].set_ylabel('三维误差（米）');axes[3].set_xlabel('任务时间（秒）')
    save(fig,'02_载荷跟踪误差.png','各轴误差=实际位置−参考位置；三维误差为欧氏范数。用于区分高度和水平偏差；不以视觉平滑替代误差评价。')
    for group,pattern,unit,meaning in [
        ('位置','无人机%d位置%s_米','米','看各机的实际运动与高度变化；位置曲线并非位置误差。'),
        ('速度','无人机%d速度%s_米每秒','米/秒','看各机加减速与转弯运动。三轴速度来自原始里程计，不通过位置数值微分生成。'),
        ('角速度','无人机%d角速度%s_弧度每秒','弧度/秒','检查转动与高频振荡；只能说明记录带宽内的变化，不能证明无更高频振动。'),
        ('力矩指令','无人机%d力矩指令%s_牛米','牛米','控制器输出力矩需求，不是测量到的电机力矩。异常增大可能提示跟踪困难。')]:
        fig,axes=plt.subplots(3,1,figsize=(10,8),sharex=True)
        for j,a in enumerate('XYZ'):
            for i in ids:axes[j].plot(t,c[pattern%(i,a)],label='无人机%d'%i)
            axes[j].set_ylabel(a+'（'+unit+'）');axes[j].legend()
        axes[-1].set_xlabel('任务时间（秒）');save(fig,'各无人机_'+group+'.png',meaning)
    fig,axes=plt.subplots(3,1,figsize=(10,8),sharex=True)
    for i in ids:
        angles=quaternion_rpy(np.column_stack([c['无人机%d四元数%s_无量纲'%(i,a)] for a in ['qw','qx','qy','qz']]))
        for j in range(3):axes[j].plot(t,angles[:,j],label='无人机%d'%i)
    for ax,label in zip(axes,['滚转','俯仰','偏航']):ax.set_ylabel(label+'（度）');ax.legend()
    axes[-1].set_xlabel('任务时间（秒）');save(fig,'各无人机_姿态.png','由记录四元数转换为ZYX欧拉角，仅用于分析展示；角度跳变可能来自±180度表示边界，不能直接解释为物理冲击。')
    fig,axes=plt.subplots(2,1,figsize=(10,7),sharex=True)
    thrust_assessment={}
    for i in ids:
        axes[0].plot(t,c['无人机%d推力指令_牛'%i],label='无人机%d'%i)
        axes[1].plot(t,c['无人机%d消息年龄_秒'%i],label='无人机%d'%i)
        models=config.get('无人机参数',{}) or {k[:-5]:v for k,v in config.get('真实配置文件快照',config.get('配置文件快照',{})).items() if k.endswith('.yaml') and isinstance(v,dict) and 'num_props' in v}
        model_name=config['参数']['mechanism']['robot_list'][i-1]
        if model_name in models:
            model=models[model_name];limit=recorded_thrust_limit(config,model)
            demand=c['无人机%d推力指令_牛'%i]
            clipped=config.get('总推力已裁剪',False)
            thrust_assessment[str(i)]={'名义最大推力_牛':limit,'最大推力指令_牛':float(max(demand)),'最小名义余量比例':float(1-max(demand)/limit),'超名义上限采样数':int(sum(demand>limit)),'注意':'已实施总推力裁剪，尚无单桨混控' if clipped else '能力筛查；原版没有因此实施实际旋翼饱和'}
            if i==ids[0]:axes[0].axhline(limit,ls='--',color='red',label='机1名义推力上限（已作总量裁剪）' if clipped else '机1名义推力上限（未实施饱和）')
    sync='物理推进' in config or config.get('模型','').startswith('直接调用')
    axes[0].set_ylabel('合推力指令（牛）');axes[1].set_ylabel('设定反馈延迟（秒）' if sync else '状态消息年龄（秒）');axes[1].set_xlabel('任务时间（秒）')
    for ax in axes:ax.legend()
    save(fig,'各无人机_推力指令与消息年龄.png',('本同步实验记录施加到模型的总推力，已作总量裁剪，尚无单桨混控与完整执行器动态。下图为设定反馈延迟，不是异步ROS消息年龄。' if sync else '推力是控制指令，不是实测拉力或实际旋翼推力；原版未实施完整执行器饱和。消息年龄=载荷消息时间−无人机消息时间，识别异步和陈旧数据。'))
    number=config.get('构型',config.get('参数组',{}).get('构型',{})).get('n',len(ids))
    if number>1:
        fig,ax=plt.subplots(figsize=(10,4));ax.plot(t,c['载荷倾角_度']);ax.set_ylabel('倾角（度）');ax.set_xlabel('任务时间（秒）')
        save(fig,'载荷_倾角.png','倾角反映载荷机体竖轴相对惯性竖轴的偏离，不等同于绳索摆角，也不能独自证明整个载荷没有平移摆动。')
    rope_error=None
    if number>1 and '载荷四元数qw_无量纲' in c:
        from scipy.spatial.transform import Rotation
        q=np.column_stack([c['载荷四元数%s_无量纲'%a] for a in ['qx','qy','qz','qw']])
        rotations=Rotation.from_quat(q).as_matrix()
        from recorded_geometry import recorded_mechanism
        mechanism=recorded_mechanism(config);gaps=[]
        fig,axes=plt.subplots(2,1,figsize=(10,7),sharex=True);rope_columns={'任务时间_秒':t}
        for i in ids:
            rho=np.array([mechanism['rho'][i-1][a.lower()] for a in 'XYZ'])
            attach=actual+np.einsum('nij,j->ni',rotations,rho)
            uav=np.column_stack([c['无人机%d位置%s_米'%(i,a)] for a in 'XYZ'])
            vector=uav-attach;length=np.linalg.norm(vector,axis=1)
            gap=length-mechanism['cable_length'][i-1];gaps.append(gap)
            direction=vector/np.maximum(length[:,None],1e-12)
            angle=np.degrees(np.arccos(np.clip(direction[:,2],-1,1)))
            for j,a in enumerate('XYZ'):rope_columns['绳索%d载荷至无人机方向%s'%(i,a)]=direction[:,j]
            rope_columns['绳索%d端点距离_米'%i]=length
            rope_columns['绳索%d偏离竖直角_度'%i]=angle
            rope_columns['绳索%d绳长残差_米'%i]=gap
            axes[0].plot(t,gap,label='绳索%d'%i);axes[1].plot(t,angle,label='绳索%d'%i)
        rope_error=float(np.max(np.abs(gaps)))
        for ax in axes:ax.legend()
        axes[1].set_xlabel('任务时间（秒）');axes[0].set_ylabel('端点距离−绳长（米）');axes[1].set_ylabel('偏离竖直角（度）')
        with (folder/'绳索几何状态.csv').open('w',encoding='utf-8-sig',newline='') as f:
            writer=csv.writer(f);writer.writerow(rope_columns);writer.writerows(zip(*rope_columns.values()))
        save(fig,'绳索_几何约束与摆角.png','使用原生输出位置、姿态与当次生效吊点参数：吊点=p+Rρ；方向=(无人机位置−吊点)/端点距离；摆角为该方向与竖直向上夹角。不可伸长绳在张紧时残差应接近零。松绳时端点连线角不等于真实绳形角；残差不是材料应变或实测拉力，也未冒充内部张紧标志。异步消息会影响残差。')
    envelope_audit={}
    radius=config.get('资料应用',{}).get('机型来源',{}).get('名义旋翼扫掠包络半径_米')
    if radius is not None:
        for index,i in enumerate(ids):
            pi=np.column_stack([c['无人机%d位置%s_米'%(i,a)] for a in 'XYZ'])
            for j in ids[:index]:
                pj=np.column_stack([c['无人机%d位置%s_米'%(j,a)] for a in 'XYZ'])
                envelope_audit['%d与%d名义球包络最小间隙_米'%(i,j)]=float(np.min(np.linalg.norm(pi-pj,axis=1))-2*radius)
        envelope_audit['限制']='基于SDF旋翼扫掠的简化球包络，不替代全几何碰撞、绳机碰撞和实机安全间距验证'
    velocity_assessment={}
    if all('载荷实际速度%s_米每秒'%a in c for a in 'XYZ'):
        speed=np.linalg.norm(np.column_stack([c['载荷实际速度%s_米每秒'%a] for a in 'XYZ']),axis=1)
        reference_speed=np.linalg.norm(np.column_stack([c['载荷参考速度%s_米每秒'%a] for a in 'XYZ']),axis=1)
        fig,ax=plt.subplots(figsize=(10,4));ax.plot(t,speed,label='载荷实际速度');ax.plot(t,reference_speed,'--',label='记录参考速度')
        ax.set_xlabel('任务时间（秒）');ax.set_ylabel('速度（米/秒）');ax.legend()
        save(fig,'运输_实际速度与参考速度.png','实际速度来自载荷原始Odometry线速度，参考来自记录的PositionCommand；不对位置差分或平滑。短暂峰值不证明能够持续巡航，也不证明真实飞机能力。')
        velocity_assessment={'实际采样峰值速度_米每秒':float(max(speed)),'参考采样峰值速度_米每秒':float(max(reference_speed))}
    result={'速度观察':velocity_assessment,'记录质量':health,'图片':made,'位置RMSE_米':float(np.sqrt(np.mean(np.sum(err**2,axis=1)))),
            '代理包络核查':envelope_audit,
            '各机推力能力筛查':thrust_assessment,
            '末段三秒最大位置误差_米':float(np.linalg.norm(err[t>=t[-1]-3],axis=1).max()),
            '最大绳长约束残差绝对值_米':rope_error,
            '注意':'未设置任务验收容差，以上不是自动成功判定；尚不代表真实产品可靠性'}
    (folder/'数据分析.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    measurement_note=('图中的状态是原版模型真实仿真状态；控制器的反馈误差、延迟及估计另见初始参数和载荷反馈与估计.csv。不是实测。' if sync else '所有状态是仿真输出，现阶段未模拟真实传感器噪声。')
    (folder/'图表解读.md').write_text('# 图表用途、公式与局限\n\n'+ '\n\n'.join(notes)+'\n\n记录质量：\n```json\n'+json.dumps(health,ensure_ascii=False,indent=2)+'\n```\n'+measurement_note+'未记录的绳索拉力不补写、不用推力冒充。',encoding='utf-8')
    from uav_data_report import export_uav_report
    details=export_uav_report(folder,c,config)
    result['无人机单机摘要']=details['单机统计']
    result['图片']+=details['新增图片']
    from error_analysis import export_error_report
    layered=export_error_report(folder)
    result['分层误差分析']=layered
    result['图片']+=layered.get('图片',[])
    (folder/'数据分析.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    from simple_results import publish_safely
    publish_safely(folder)
    return result

if __name__=='__main__':
    import sys
    print(json.dumps(analyze(sys.argv[1]),ensure_ascii=False))
