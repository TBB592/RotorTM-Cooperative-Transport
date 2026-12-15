
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
from profile_selection import recorded_thrust_limit
"""Export UAV records and interpretable plots from saved states only."""
import csv,hashlib,json,re
from pathlib import Path
import numpy as np


def register_plot_font(api,font):
    if hasattr(api.fontManager,'addfont'):api.fontManager.addfont(str(font))
    else:api.fontManager.ttflist.extend(api.createFontList([str(font)]))


def plot_font_family(api):
    """Use a CJK font on Windows, WSL, Linux or macOS, including older Matplotlib."""
    candidates = ('C:/Windows/Fonts/msyh.ttc', '/mnt/c/Windows/Fonts/msyh.ttc',
                  '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
                  '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc',
                  '/System/Library/Fonts/PingFang.ttc')
    for font in candidates:
        if Path(font).is_file():
            register_plot_font(api, font)
            return api.FontProperties(fname=font).get_name()
    for entry in api.fontManager.ttflist:
        if entry.name in ('Microsoft YaHei', 'Noto Sans CJK SC', 'Source Han Sans SC', 'SimHei'):
            return entry.name
    raise FileNotFoundError('生成中文图表需要微软雅黑或 Noto Sans CJK 等中文字体，Linux 可安装 fonts-noto-cjk')


def build_uav_columns(t,c,i,limit=None):
    prefix='无人机%d'%i
    out={'任务时间_秒':np.asarray(t)}
    out.update({k:v for k,v in c.items() if k.startswith(prefix)})
    def vectors(group,unit):return np.column_stack([c[prefix+group+a+'_'+unit] for a in 'XYZ'])
    q=np.column_stack([c[prefix+'四元数'+a+'_无量纲'] for a in ['qw','qx','qy','qz']])
    norm=np.linalg.norm(q,axis=1)
    if np.any(norm<1e-10):raise ValueError('无效四元数，不能补写姿态')
    w,x,y,z=(q/norm[:,None]).T
    angles=np.degrees(np.column_stack([np.arctan2(2*(w*x+y*z),1-2*(x*x+y*y)),
        np.arcsin(np.clip(2*(w*y-z*x),-1,1)),np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))]))
    for j,label in enumerate(['滚转角','俯仰角','偏航角']):out[prefix+label+'_度']=angles[:,j]
    out[prefix+'速度大小_米每秒']=np.linalg.norm(vectors('速度','米每秒'),axis=1)
    out[prefix+'机体倾角_度']=np.degrees(np.arccos(np.clip(1-2*(x*x+y*y),-1,1)))
    out[prefix+'角速度大小_弧度每秒']=np.linalg.norm(vectors('角速度','弧度每秒'),axis=1)
    out[prefix+'力矩指令大小_牛米']=np.linalg.norm(vectors('力矩指令','牛米'),axis=1)
    out[prefix+'四元数模长偏差_无量纲']=abs(norm-1)
    if limit is not None:
        if limit<=0 or not np.isfinite(limit):raise ValueError('无效推力上限')
        out[prefix+'名义推力余量比例']=1-c[prefix+'推力指令_牛']/limit
    return out


def write_columns(path,columns):
    with Path(path).open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f);writer.writerow(columns);writer.writerows(zip(*columns.values()))


def export_uav_report(folder,c=None,config=None,plots=True):
    folder=Path(folder);source=folder/'中文采样数据.csv';digest=hashlib.sha256(source.read_bytes()).hexdigest()
    if c is None:
        with source.open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
        if not rows:raise ValueError('没有任务段采样，不能生成正常结果')
        c={k:np.array([float(r[k]) for r in rows]) for k in rows[0]}
    if config is None:config=json.loads((folder/'初始参数与来源.json').read_text(encoding='utf-8'))
    t=c['任务时间_秒']
    if len(t)<2 or not np.all(np.diff(t)>0):raise ValueError('数据时间须严格递增')
    ids=sorted(int(re.fullmatch(r'无人机(\d+)位置X_米',k)[1]) for k in c if re.fullmatch(r'无人机(\d+)位置X_米',k))
    tables={};summaries=[];parameters=[];made=[]
    def position(i):return np.column_stack([c['无人机%d位置%s_米'%(i,a)] for a in 'XYZ'])
    for i in ids:
        prefix='无人机%d'%i;model_name=config['参数']['mechanism']['robot_list'][i-1]
        model=config.get('无人机参数',{}).get(model_name) or config.get('配置文件快照',{}).get(model_name+'.yaml')
        limit=recorded_thrust_limit(config,model)
        table=build_uav_columns(t,c,i,limit);tables[i]=table
        write_columns(folder/(prefix+'_完整状态与控制数据.csv'),table)
        f=c[prefix+'推力指令_牛'];pos=position(i)
        row={'无人机编号':i,'采样数':len(t),'起始时间_秒':float(t[0]),'末次时间_秒':float(t[-1]),
             '采样轨迹长度_米':float(np.linalg.norm(np.diff(pos,axis=0),axis=1).sum()),
             '速度峰值_米每秒':float(table[prefix+'速度大小_米每秒'].max()),
             '机体倾角峰值_度':float(table[prefix+'机体倾角_度'].max()),
             '角速度峰值_弧度每秒':float(table[prefix+'角速度大小_弧度每秒'].max()),
             '最小推力_牛':float(f.min()),'最大推力_牛':float(f.max()),
             '时均推力_牛':float(np.sum((f[1:]+f[:-1])*.5*np.diff(t))/(t[-1]-t[0])),
             '力矩指令大小峰值_牛米':float(table[prefix+'力矩指令大小_牛米'].max()),
             '名义最大推力_牛':limit,'最小名义推力余量比例':float(table[prefix+'名义推力余量比例'].min()) if limit else None,
             'Z位置最小_米':float(pos[:,2].min()),'Z位置最大_米':float(pos[:,2].max())}
        summaries.append(row)
        parameters.append({'无人机编号':i,'模型名':model_name,'参数':model,'来源':'本次初始参数与来源.json；缺失时不从当前配置反填'})
    with (folder/'三架无人机数据摘要.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(summaries[0]));writer.writeheader();writer.writerows(summaries)
    distances={};pairs={'任务时间_秒':t}
    for j,i in enumerate(ids):
        for k in ids[:j]:
            label='无人机%d与%d中心距离_米'%(k,i)
            values=np.linalg.norm(position(i)-position(k),axis=1);pairs[label]=values
            distances[label]={'最小值':float(values.min()),'最大值':float(values.max())}
    write_columns(folder/'无人机间距数据.csv',pairs)
    summary={'来源文件':source.name,'来源SHA256':digest,'样本数':len(t),'原始列数':len(c),'单机统计':summaries,
             '参数快照':parameters,'机间距离':distances,
             '定义':{'速度大小':'sqrt(vx²+vy²+vz²)，来自状态速度，不用位置差分',
                     '机体倾角':'acos(R33)，不同于载荷倾角与绳索摆角',
                     '名义推力余量':'1-F/Fmax；不是全部执行器的安全余量',
                     '力矩指令':'机体系控制输出；不是传感器实测或单个电机力矩',
                     '位置坐标':'仿真惯性系坐标，Z不是未经定义的离地高度',
                     '未记录':'各机独立期望位置与姿态、真实绳索拉力、电机实际RPM、电流与电功率均不能从该表直接输出'}}
    if plots:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from mpl_toolkits.mplot3d import Axes3D  # Registers projection on Matplotlib3.1.
        from matplotlib import font_manager
        plt.rcParams.update({'font.family':plot_font_family(font_manager),'axes.unicode_minus':False})
        def save(fig,name):
            fig.tight_layout();fig.savefig(folder/name,dpi=150,bbox_inches='tight');plt.close(fig);made.append(name)
        load=np.column_stack([c['载荷实际%s_米'%a] for a in 'XYZ'])
        desired=np.column_stack([c['载荷参考%s_米'%a] for a in 'XYZ'])
        fig=plt.figure(figsize=(9,7));ax=fig.add_subplot(111,projection='3d')
        ax.plot(*desired.T,'--',label='载荷参考');ax.plot(*load.T,label='载荷实际',linewidth=1.8)
        for i in ids:ax.plot(*position(i).T,label='无人机%d实际'%i,alpha=.8)
        extent=np.ptp(np.vstack([load,*[position(i) for i in ids]]),axis=0)
        if hasattr(ax,'set_box_aspect'):ax.set_box_aspect(np.maximum(extent,.1))
        else:
            # Matplotlib3.1 has no box-aspect setter. Keep equal coordinate spans
            # and state the display limitation; never rescale recorded positions.
            allpoints=np.vstack([load,*[position(i) for i in ids]])
            center=(allpoints.min(axis=0)+allpoints.max(axis=0))/2;half=max(float(extent.max())/2,.1)
            ax.set_xlim(center[0]-half,center[0]+half);ax.set_ylim(center[1]-half,center[1]+half);ax.set_zlim(center[2]-half,center[2]+half)
            ax.text2D(.02,.02,'旧版绘图：坐标跨度相同，屏幕盒比例不作物理量解读',transform=ax.transAxes,fontsize=8)
        ax.set(xlabel='X（米）',ylabel='Y（米）',title='三维实际轨迹与载荷参考')
        ax.text2D(.965,.61,'Z（米）',transform=ax.transAxes,rotation=90,ha='center')
        ax.legend(loc='upper left',fontsize=9);save(fig,'12_三维实际轨迹.png')
        fig,axes=plt.subplots(2,1,figsize=(10,7),sharex=True)
        for index,i in enumerate(ids):axes[0].plot(t,tables[i]['无人机%d机体倾角_度'%i],label='无人机%d'%i,linestyle=['-','--',':'][index%3])
        axes[0].set(ylabel='无人机机体倾角（度）',title='无人机倾斜与载荷倾斜分开观察（上下纵轴尺度不同）');axes[0].legend()
        axes[1].plot(t,c['载荷倾角_度'],color='black',label='载荷');axes[1].set(ylabel='载荷倾角（度）',xlabel='任务时间（秒）');axes[1].legend()
        for ax in axes:ax.grid(alpha=.25)
        save(fig,'13_无人机倾角与载荷倾角.png')
        fig,ax=plt.subplots(figsize=(10,4.8))
        for label,values in pairs.items():
            if label!='任务时间_秒':ax.plot(t,values,label=label.replace('中心距离_米',''))
        ax.set(xlabel='任务时间（秒）',ylabel='机体中心三维距离（米）',title='无人机中心间距（纵轴局部放大，不能代替桨叶间隙）')
        ax.ticklabel_format(axis='y',style='plain',useOffset=False)
        ax.grid(alpha=.25);ax.legend();save(fig,'14_无人机中心间距.png')
    summary['新增图片']=made
    (folder/'无人机数据摘要.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
    lines=['# 三架无人机数据说明','','来源：'+source.name+'，SHA256：'+digest,'',
           '每架无人机均导出原始状态和控制列，新增速度大小、欧拉角、机体倾角与力矩范数等派生列。原始CSV未修改。',
           '原始列保留原名称；新列是数学转换，不是新增传感器测量。四元数只在计算派生角度时归一化，原始四元数列保持原值。','',
           '|无人机|速度峰值(m/s)|倾角峰值(度)|推力峰值(N)|最小名义推力余量|', '|---|---:|---:|---:|---:|']
    for r in summaries:lines.append('|%s|%.6f|%.6f|%.6f|%s|'%(r['无人机编号'],r['速度峰值_米每秒'],r['机体倾角峰值_度'],r['最大推力_牛'],('%.3f%%'%(100*r['最小名义推力余量比例'])) if r['最小名义推力余量比例'] is not None else '未记录上限'))
    lines+=['','## 新增图的意义','',
        '- 12_三维实际轨迹：看载荷与三机的空间运动及竖向分离；只画载荷参考，不补造各机参考。',
        '- 13_无人机倾角与载荷倾角：看飞机倾斜提供水平作用力时，载荷能否维持姿态；两幅图尺度不同，必须读数。飞机有倾角不等于失稳。',
        '- 14_无人机中心间距：观察队形伸缩与相互接近。未取得完整旋翼包络，不能据中心间距直接判断无碰撞。','',
        '既有11张图的逐图解释见图表解读.md。没有记录各机独立参考，不能输出单机位置/姿态跟踪误差；推力不能冒充绳索拉力，力矩不能冒充电机实测值。',
        '数据为仿真真实状态记录，不是真机测量。本次参数快照见无人机数据摘要.json。']
    (folder/'无人机数据与新增图说明.md').write_text('\n'.join(lines),encoding='utf-8')
    if hashlib.sha256(source.read_bytes()).hexdigest()!=digest:raise RuntimeError('原始CSV被意外修改')
    return summary


if __name__=='__main__':
    import sys
    summary=export_uav_report(sys.argv[1]);print(json.dumps(summary,ensure_ascii=False,indent=2))
