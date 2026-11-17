from pathlib import Path
import sys,csv,json,hashlib
import numpy as np
from scipy.signal import find_peaks
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
root=Path('F:/空中合力/Git工作副本')
run=root/'数据/01_箱体研究/箱体NMPC改进验证_20261110/第0002次_2026年11月10日_11时36分13秒'
sys.path.insert(0,str(root/'第一阶段的代码2/src/planning'))
from figure_eight import FigureEightMission
mission=FigureEightMission()
p=run/'中文采样数据.csv';digest=hashlib.sha256(p.read_bytes()).hexdigest()
with p.open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
c={k:np.array([float(r[k]) for r in rows]) for k in rows[0]};t=c['任务时间_秒']
pos=np.column_stack([c['载荷实际'+a+'_米'] for a in 'XYZ'])
ref=np.column_stack([c['载荷参考'+a+'_米'] for a in 'XYZ'])
e=pos-ref;norm=np.linalg.norm(e,axis=1)
out=root/'报告/项目进度与实现详解_20261110/峰谷定位';out.mkdir(parents=True,exist_ok=True)
font=FontProperties(fname='C:/Windows/Fonts/msyh.ttc');plt.rcParams['font.family']=font.get_name();plt.rcParams['axes.unicode_minus']=False
results=[];indices={}
for column,values in [('X',e[:,0]),('Y',e[:,1]),('Z',e[:,2]),('三维',norm)]:
    # Explicit reproducible display threshold, not smoothing or success selection.
    threshold=np.max(abs(values))*.01
    found=[]
    for sign,kind in [(1,'峰'),(-1,'谷')]:
        ix,_=find_peaks(sign*values,prominence=threshold,distance=5)
        for i in ix:
            if not (2<t[i]<mission.motion_duration-2):continue
            pp,v,a,j=mission.sample(float(t[i]));u=t[i]/mission.motion_duration
            theta=mission.phase*(10*u**3-15*u**4+6*u**5)
            lap=int(theta//(2*np.pi))+1;loc=theta%(2*np.pi)
            location=('右叶上部' if loc<np.pi/2 else '右叶下部' if loc<np.pi else '左叶上部' if loc<3*np.pi/2 else '左叶下部')
            direction=('正X' if v[0]>0 else '负X')+'、'+('正Y' if v[1]>0 else '负Y')
            r={'通道':column,'类型':kind,'时间_秒':float(t[i]),'误差_毫米':float(values[i]*1000),'参考X_米':float(pp[0]),'参考Y_米':float(pp[1]),'实际X_米':float(pos[i,0]),'实际Y_米':float(pos[i,1]),'实际Z_米':float(pos[i,2]),'圈数':lap,'位置区段':location,'方向':direction,'参考速度_米每秒':float(np.linalg.norm(v)),'参考加速度X':float(a[0]),'参考加速度Y':float(a[1]),'参考jerkX':float(j[0]),'参考jerkY':float(j[1]),'采样下标':int(i)}
            results.append(r);found.append((i,kind))
    indices[column]=sorted(found)
overall=[r for r in results if r['通道']=='三维' and r['类型']=='峰'];overall.sort(key=lambda r:r['时间_秒'])
for n,r in enumerate(overall,1):r['标号']='P'+str(n)
fig,axs=plt.subplots(2,1,figsize=(12,11))
ax=axs[0];ax.plot(ref[:,0],ref[:,1],color='lightgray',lw=3,label='八字参考，两圈重叠')
for r in overall:
    x,y=r['参考X_米'],r['参考Y_米'];ax.scatter(x,y,s=28)
    ax.annotate(f"{r['标号']} {r['时间_秒']:.1f}s",(x,y),xytext=(6,8 if r['圈数']==1 else -17),textcoords='offset points',fontsize=8)
ax.scatter([0],[0],c='black',marker='x',label='起点和终点')
ax.set(xlabel='世界X（米）',ylabel='世界Y（米）',title='三维误差峰值在参考轨迹上的位置；实际坐标另见表，差异为毫米量级',xlim=(-3.1,3.35),ylim=(-2.35,2.4));ax.set_aspect('equal');ax.grid(alpha=.3);ax.legend()
ax=axs[1];ax.plot(t,norm*1000,label='三维误差');
for r in overall:
    ax.scatter(r['时间_秒'],r['误差_毫米'],s=22);ax.annotate(r['标号'],(r['时间_秒'],r['误差_毫米']),xytext=(0,8),textcoords='offset points',ha='center',fontsize=8)
ax.set(xlabel='任务时间（秒）',ylabel='三维误差（毫米）',title='与上图同编号对应，不是每个峰都代表一个转弯');ax.grid(alpha=.3)
fig.tight_layout();fig.savefig(out/'误差峰值与轨迹位置对应.png',dpi=160);plt.close(fig)
fig,axs=plt.subplots(4,1,figsize=(13,12),sharex=True)
for ax,(column,values) in zip(axs,[('X',e[:,0]),('Y',e[:,1]),('Z',e[:,2]),('三维',norm)]):
    ax.plot(t,values*1000)
    for i,kind in indices[column]:
        ax.scatter(t[i],values[i]*1000,s=12)
        ax.annotate(f'{t[i]:.1f}',(t[i],values[i]*1000),xytext=(0,7 if kind=='峰' else -12),textcoords='offset points',ha='center',fontsize=7)
    ax.set_ylabel(column+'误差（毫米）');ax.grid(alpha=.25)
axs[0].set_title('峰谷标注；显著度阈值为各通道绝对峰值的1%，不平滑原始曲线，首尾2秒不作主体定位')
axs[-1].set_xlabel('任务时间（秒）');fig.tight_layout();fig.savefig(out/'各轴峰谷时间标注.png',dpi=150);plt.close(fig)
md=['# 载荷误差峰谷定位','','来源：'+str(run),'','本次只读原始CSV并定位已有实验，不重跑、不改飞控。峰谷为0.05秒采样中的局部极值，不声称连续时间精确极值。显著度阈值为每通道最大绝对误差的1%，相邻极值搜索至少间隔0.25秒，忽略首尾2秒以突出主体运输；不是把小波动删除出原始数据。','', '## 三维误差峰值对应位置','','位置表使用参考XY定位，实际XYZ在完整明细里；误差为毫米量级，平面图上通常难分辨。','', '|编号|时间 秒|误差 毫米|第几圈|参考位置X Y 米|位置区段|运动方向|','|---|---:|---:|---:|---|---|---|']
for r in overall:md.append(f"|{r['标号']}|{r['时间_秒']:.2f}|{r['误差_毫米']:.4f}|{r['圈数']}|({r['参考X_米']:.3f}, {r['参考Y_米']:.3f})|{r['位置区段']}|{r['方向']}|")
md+=['','## 每个分量的全部主体峰谷','', '|通道|类型|时间 秒|误差 毫米|圈数|参考X Y 米|方向|','|---|---|---:|---:|---:|---|---|']
for r in sorted(results,key=lambda r:(['X','Y','Z','三维'].index(r['通道']),r['时间_秒'])):md.append(f"|{r['通道']}|{r['类型']}|{r['时间_秒']:.2f}|{r['误差_毫米']:.5f}|{r['圈数']}|({r['参考X_米']:.3f}, {r['参考Y_米']:.3f})|{r['方向']}|")
md+=['','## 原因解释的证据边界','','位置和方向由记录时间与已验证解析参考计算；这些是可核查定位。峰谷在误差的导数约为零时发生，即实际和参考速度在相应分量接近，并不要求参考位置处于最外侧或参考加速度最大。','', 'Y参考是sin(2θ)，比X的sinθ变化更频繁；误差受方向变化和有限跟踪动态共同驱动，Z还受倾斜后竖直推力与绳索耦合影响。它们是机制解释，不能单凭位置对应认定每个峰的唯一原因；严格因果需要对齐预测、姿态、推力并进行隔离对照。','', '三维误差的负分量经平方后也贡献正值，因此正峰和负谷都可能产生三维误差峰。中段相位推进较快，误差包络也较大，但不是每个曲率峰必然出现误差峰。','', '图中两圈共4个叶瓣；检测到的误差峰数量不是转弯次数，也不是摆动次数。','', '![峰值对应位置](误差峰值与轨迹位置对应.png)','','![分量峰谷](各轴峰谷时间标注.png)','','原始CSV SHA256：'+digest]
mask=(t>5)&(t<mission.motion_duration-5)
refs=[mission.sample(float(z)) for z in t];acc=np.array([r[2] for r in refs]);jerk=np.array([r[3] for r in refs])
md+=['','## 实际对齐得到的相关性','','使用5秒至运动结束前5秒的记录窗口，计算误差与同一时刻参考加速度、jerk的Pearson相关系数；不平滑，不用相关性宣称唯一因果。','', '|通道|与参考加速度的相关系数|与参考jerk的相关系数|','|---|---:|---:|']
for i,a in enumerate('XY'):md.append(f'|{a}|{np.corrcoef(e[mask,i],acc[mask,i])[0,1]:.4f}|{np.corrcoef(e[mask,i],jerk[mask,i])[0,1]:.4f}|')
md+=['','当前X/Y误差与jerk反向起伏的对应比与加速度更强，支持有限跟踪动态在加速度改变阶段留下残差的解释；不能由此确定具体由NMPC权重、姿态接口或某一个增益单独造成。','', '正误差在向负轴运动时可能表示落后，在向正轴运动时可能表示超前；必须结合速度方向，不应把所有正峰叫超前、所有负谷叫滞后。']
(out/'峰谷位置与解释.md').write_text('\n'.join(md),encoding='utf-8')
(out/'完整峰谷明细.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
assert hashlib.sha256(p.read_bytes()).hexdigest()==digest
print(json.dumps({'三维峰值':overall,'各通道极值数':{k:len(v) for k,v in indices.items()},'输出':str(out)},ensure_ascii=False))
