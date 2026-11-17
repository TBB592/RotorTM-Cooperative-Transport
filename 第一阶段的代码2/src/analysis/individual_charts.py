"""Separate aircraft dashboards and restored fleet trajectory views."""
from pathlib import Path
import re,json
import numpy as np

def export_individual(folder,c,config,save=None):
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D  # Registers projection on Ubuntu Matplotlib 3.1.
    from matplotlib import font_manager
    from uav_data_report import register_plot_font
    from core_charts import angles,common_range
    font=next(p for p in [Path('C:/Windows/Fonts/msyh.ttc'),Path('/mnt/c/Windows/Fonts/msyh.ttc')] if p.exists())
    register_plot_font(font_manager,font);plt.rcParams.update({'font.family':font_manager.FontProperties(fname=str(font)).get_name(),'axes.unicode_minus':False})
    folder=Path(folder);t=c['任务时间_秒'];out={'单机图片':[],'整体图片':[],'单机摘要':{}}
    ids=sorted(int(re.fullmatch(r'无人机(\d+)位置X_米',k)[1]) for k in c if re.fullmatch(r'无人机(\d+)位置X_米',k))
    def emit(fig,name,title,note):
        if save is not None:save(fig,name,title,note)
        else:
            fig.suptitle(title,fontsize=13)
            for ax in fig.axes:ax.grid(alpha=.25)
            fig.tight_layout(rect=(0,.045,1,.95));fig.text(.5,.012,'记录的仿真状态与控制指令；非传感器实测',ha='center',fontsize=9)
            fig.savefig(folder/name,dpi=145);plt.close(fig)
    vector=lambda i,g,u:np.column_stack([c['无人机%d%s%s_%s'%(i,g,a,u)] for a in 'XYZ'])
    for i in ids:
        needed=['无人机%d%s%s_%s'%(i,g,a,u) for g,u in [('位置','米'),('速度','米每秒'),('角速度','弧度每秒'),('力矩指令','牛米')] for a in 'XYZ']
        needed+=['无人机%d四元数%s_无量纲'%(i,a) for a in ['qw','qx','qy','qz']]+['无人机%d推力指令_牛'%i]
        if not all(k in c for k in needed):continue
        p=vector(i,'位置','米');v=vector(i,'速度','米每秒');omega=vector(i,'角速度','弧度每秒')
        moment=vector(i,'力矩指令','牛米');F=c['无人机%d推力指令_牛'%i]
        q=np.column_stack([c['无人机%d四元数%s_无量纲'%(i,a)] for a in ['qw','qx','qy','qz']]);a=angles(q)
        fig,axs=plt.subplots(3,2,figsize=(12,8.5),sharex=True)
        groups=[(axs[0,0],p,'位置（米）','XYZ'),(axs[0,1],v,'速度（米/秒）','XYZ'),
                (axs[1,0],a,'姿态角（度）',['滚转','俯仰','偏航']),
                (axs[2,0],omega*180/np.pi,'角速度（度/秒）','XYZ'),
                (axs[2,1],moment*1000,'力矩指令（毫牛·米）','XYZ')]
        for ax,data,label,labels in groups:
            for k,axis in enumerate(labels):ax.plot(t,data[:,k],label=axis,ls=['-','--',':'][k],color=['#1976a3','#d57820','#2d8659'][k])
            ax.set_ylabel(label);ax.legend(loc='upper right',fontsize=8,ncol=3)
            ax.ticklabel_format(axis='y',style='plain',useOffset=False)
        axs[1,1].plot(t,F,color='#1976a3');axs[1,1].set_ylabel('总推力指令（牛）');axs[1,1].ticklabel_format(axis='y',style='plain',useOffset=False)
        from profile_selection import recorded_thrust_limit
        names=config.get('参数',{}).get('mechanism',{}).get('robot_list',[]);modelname=names[i-1] if i<=len(names) else None
        model=config.get('无人机参数',{}).get(modelname) or config.get('真实配置文件快照',config.get('配置文件快照',{})).get(str(modelname)+'.yaml')
        limit=recorded_thrust_limit(config,model)
        if limit is not None:axs[1,1].set_title('记录总推力上限 %.2f N；最小名义余量 %.1f%%'%(limit,100*(1-F.max()/limit)),fontsize=9)
        for ax in axs[-1]:ax.set_xlabel('任务时间（秒）')
        speed=np.linalg.norm(v,axis=1);rotation=np.linalg.norm(omega,axis=1)*180/np.pi;torque=np.linalg.norm(moment,axis=1)*1000
        peak=lambda value:{'数值':float(np.max(value)),'时刻_秒':float(t[int(np.argmax(value))])}
        out['单机摘要'][str(i)]={'速度峰值_米每秒':float(speed.max()),'速度峰值时刻_秒':float(t[speed.argmax()]),
            '滚转绝对峰值_度':float(np.max(abs(a[:,0]))),'俯仰绝对峰值_度':float(np.max(abs(a[:,1]))),'偏航绝对峰值_度':float(np.max(abs(a[:,2]))),
            '总推力最小_牛':float(F.min()),'总推力最大_牛':float(F.max()),'总推力峰值时刻_秒':float(t[F.argmax()]),
            '总推力上限_牛':limit,'最小名义推力余量比例':float(1-F.max()/limit) if limit else None,
            '角速度模峰值_度每秒':float(rotation.max()),'力矩模峰值_毫牛米':float(torque.max()),
            '实际起点XYZ_米':p[0].tolist(),'实际终点XYZ_米':p[-1].tolist()}
        name='单机%d_状态与控制.png'%i
        emit(fig,name,'无人机%d独立数据图'%i,'六个子图依次为位置、速度、姿态、总推力指令、角速度和力矩。仅同一架飞机内三轴对比，不叠加其他飞机。角速度由rad/s换成度/s，力矩由N·m换成mN·m，表格原单位不变。')
        out['单机图片'].append(name)
    loadkeys=['载荷'+k+a+'_米' for k in ['实际','参考'] for a in 'XYZ']
    if ids and all(k in c for k in loadkeys):
        load=np.column_stack([c['载荷实际'+a+'_米'] for a in 'XYZ']);ref=np.column_stack([c['载荷参考'+a+'_米'] for a in 'XYZ'])
        fig,ax=plt.subplots(figsize=(9.5,7));ax.plot(ref[:,0],ref[:,1],'--',c='black',lw=1.8,label='载荷参考')
        ax.plot(load[:,0],load[:,1],c='#c23b34',label='载荷实际')
        for j,i in enumerate(ids):
            p=vector(i,'位置','米');ax.plot(p[:,0],p[:,1],label='无人机%d实际'%i,ls=['-',':','-.'][j%3],alpha=.8)
        ax.set(xlabel='世界X（米）',ylabel='世界Y（米）');ax.set_aspect('equal',adjustable='datalim')
        ax.legend(loc='upper center',bbox_to_anchor=(.5,1.02),ncol=3,fontsize=8)
        name='整体07_载荷与各机平面轨迹.png';emit(fig,name,'载荷与三机平面轨迹总览','保留整体轨迹对比。不同飞机用不同颜色和线型，重合可能反映协同运动；判断小误差用误差图，不人为错开轨迹。')
        out['整体图片'].append(name)
        fig=plt.figure(figsize=(9.5,7));ax=fig.add_subplot(111,projection='3d');ax.plot(*ref.T,'--',c='black',label='载荷参考');ax.plot(*load.T,c='#c23b34',label='载荷实际')
        points=[load]
        for j,i in enumerate(ids):
            p=vector(i,'位置','米');points.append(p);ax.plot(*p.T,label='无人机%d实际'%i,ls=['-',':','-.'][j%3],alpha=.85)
        stack=np.vstack(points);extent=np.ptp(stack,axis=0)
        if hasattr(ax,'set_box_aspect'):ax.set_box_aspect(np.maximum(extent,.1))
        else:
            center=(stack.min(axis=0)+stack.max(axis=0))/2;half=max(float(extent.max()/2),.1)
            ax.set_xlim(center[0]-half,center[0]+half);ax.set_ylim(center[1]-half,center[1]+half);ax.set_zlim(center[2]-half,center[2]+half)
        ax.set(xlabel='X（米）',ylabel='Y（米）',zlabel='Z（米）');ax.view_init(elev=25,azim=-60)
        ax.legend(loc='upper center',bbox_to_anchor=(.5,1.04),ncol=3,fontsize=8)
        name='整体08_三维协同轨迹.png';emit(fig,name,'无人机与载荷三维实际轨迹','三维图看高度分离和空间队形，坐标原点不是地面。旧版绘图库未必严格屏幕等比例，读轴刻度；三维轨迹不能代替完整碰撞检查。')
        out['整体图片'].append(name)
    (folder/'单机图表数值摘要.json').write_text(json.dumps(out,ensure_ascii=False,indent=2),encoding='utf-8')
    return out
