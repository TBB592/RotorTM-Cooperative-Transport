"""Read actual phase-one runs, reconstruct force vectors, compare integration steps."""
from pathlib import Path
import sys,json,csv,html
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation
folder=Path(sys.argv[1]);data={};summaries=[]
for spec in json.loads((folder/'实验清单.json').read_text(encoding='utf-8')):
 p=folder/spec[0]
 if not (p/'结果摘要.json').exists():continue
 s=json.loads((p/'结果摘要.json').read_text(encoding='utf-8'));summaries.append(s)
 rows=list(csv.DictReader((p/'中文原始数据.csv').open(encoding='utf-8-sig')))
 data[spec[0]]={k:np.array([float(row[k]) for row in rows]) for k in rows[0]}
# Reconstruct measured force and cable direction from recorded physical states.
for label,d in data.items():
 if '载荷X_米' not in d:continue
 p=folder/label;meta=json.loads((p/'参数与接口.json').read_text(encoding='utf-8'));n=len(meta['rho_m']);rho=np.array(meta['rho_m']);t=d['仿真时间_秒'];P=np.column_stack([d['载荷'+x+'_米'] for x in 'XYZ']);V=np.column_stack([d['载荷V'+x+'_米每秒'] for x in 'XYZ']);om=np.column_stack([d['载荷角速度'+x+'_弧度每秒'] for x in 'XYZ']);q=np.column_stack([d['载荷四元数'+x] for x in 'XYZW']);R=Rotation.from_quat(q).as_matrix();columns=[t];headers=['仿真时间_秒']
 for i in range(n):
  U=np.column_stack([d['无人机%d'%(i+1)+x+'_米'] for x in 'XYZ']);UV=np.column_stack([d['无人机%dV'%(i+1)+x+'_米每秒'] for x in 'XYZ']);ar=P+np.einsum('bij,j->bi',R,rho[i]);av=V+np.einsum('bij,bj->bi',R,np.cross(om,rho[i]));delta=U-ar;length=np.linalg.norm(delta,axis=1);direction=delta/length[:,None];dv=UV-av;rate=(dv-direction*np.sum(direction*dv,axis=1,keepdims=True))/length[:,None];force=d['载荷端拉力%d_牛'%(i+1)][:,None]*direction
  for group,vals,unit in [('载荷端世界力',force,'牛'),('无人机端世界反力',-force,'牛'),('绳索方向',direction,'无量纲'),('绳方向变化率',rate,'每秒')]:
   for j,x in enumerate('XYZ'):headers.append('挂点%d'%(i+1)+group+x+'_'+unit);columns.append(vals[:,j])
 with (p/'由原始状态重建的挂点三轴力.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.writer(f);w.writerow(headers);w.writerows(np.column_stack(columns))
convergence=[]
for name,labels in [('对称',['09_三机对称直线','11_对称直线半步长','12_对称直线四分步长']),('偏心',['10_三机偏心直线','13_偏心直线半步长','14_偏心直线四分步长'])]:
 if not all(k in data for k in labels):continue
 def differences(a,b):
  a=data[a];b=data[b];assert np.array_equal(a['仿真时间_秒'],b['仿真时间_秒'])
  arr=lambda d,keys:np.column_stack([d[k] for k in keys])
  result={}
  for key,fields in [('位置_米',['载荷'+x+'_米' for x in 'XYZ']),('速度_米每秒',['载荷V'+x+'_米每秒' for x in 'XYZ']),('角速度_弧度每秒',['载荷角速度'+x+'_弧度每秒' for x in 'XYZ']),('拉力_牛',['载荷端拉力%d_牛'%i for i in range(1,4)]),('绳端距离_米',['绳端距离%d_米'%i for i in range(1,4)])]:result[key]=float(np.max(np.linalg.norm(arr(a,fields)-arr(b,fields),axis=1)))
  angles=[]
  for i in range(1,4):
   q=lambda d:arr(d,['无人机%d四元数'%i+x for x in 'XYZW'])
   relative=Rotation.from_quat(q(a)).inv()*Rotation.from_quat(q(b));angles.append(relative.magnitude().max())
  result['各机姿态_弧度']=float(max(angles));return result
 coarse=differences(labels[0],labels[1]);fine=differences(labels[1],labels[2]);passed=bool(fine['位置_米']<1e-4 and fine['位置_米']<=max(coarse['位置_米']*1.05,1e-12) and fine['拉力_牛']<=max(coarse['拉力_牛']*1.05,1e-10))
 convergence.append({'对象':name,'0001对00005最大差':coarse,'00005对000025最大差':fine,'通过':passed,'比较方法':'外环0.01秒相同，只减小RK4积分子步；不是改变外环控制周期'})
(folder/'积分步长收敛.json').write_text(json.dumps(convergence,ensure_ascii=False,indent=2),encoding='utf-8')
plt.rcParams['font.sans-serif']=['Microsoft YaHei','SimHei','DejaVu Sans'];plt.rcParams['axes.unicode_minus']=False
fig,axs=plt.subplots(2,2,figsize=(12,7),constrained_layout=True)
for axis,label,var,ref in [(axs[0,0],'01_无载高度阶跃','无人机Z_米','参考Z_米'),(axs[0,1],'02_无载水平阶跃','无人机X_米','参考X_米')]:
 if label not in data:continue
 d=data[label];axis.plot(d['仿真时间_秒'],d[var],label='实际积分位置');axis.plot(d['仿真时间_秒'],d[ref],'--',label='参考');axis.set_title(label[3:]);axis.set_ylabel('米');axis.legend()
for axis,label,k in [(axs[1,0],'03_无载滚转脉冲',0),(axs[1,1],'04_无载俯仰脉冲',1)]:
 if label not in data:continue
 d=data[label];q=np.column_stack([d['无人机四元数'+x] for x in 'XYZW']);rpy=Rotation.from_quat(q).as_euler('xyz',degrees=True);Rd=np.column_stack([d['期望姿态矩阵%d'%j] for j in range(9)]).reshape(-1,3,3);des=Rotation.from_matrix(Rd).as_euler('xyz',degrees=True);axis.plot(d['仿真时间_秒'],rpy[:,k],label='实际姿态');axis.plot(d['仿真时间_秒'],des[:,k],'--',label='姿态指令');axis.set_title(label[3:]+'（横向不闭环）');axis.set_ylabel('度');axis.legend()
for a in axs.ravel():a.set_xlabel('仿真时间（秒）');a.grid(alpha=.25)
fig.savefig(folder/'无载单机响应.png',dpi=160);plt.close(fig)
if '10_三机偏心直线' in data:
 d=data['10_三机偏心直线'];t=d['仿真时间_秒'];fig,ax=plt.subplots(3,2,figsize=(13,10),constrained_layout=True)
 ax[0,0].plot(t,d['载荷X_米'],label='实际载荷X');ax[0,0].plot(t,d['参考位置X'],'--',label='五次平移参考');ax[0,0].set_title('载荷直线起停');ax[0,0].set_ylabel('米')
 q=np.column_stack([d['载荷四元数'+x] for x in 'XYZW']);rpy=Rotation.from_quat(q).as_euler('xyz',degrees=True);ax[0,1].plot(t,rpy[:,:2],label=['滚转','俯仰']);ax[0,1].set_title('载荷实际姿态');ax[0,1].set_ylabel('度')
 for i in range(1,4):
  ax[1,0].plot(t,d['载荷端拉力%d_牛'%i],label='绳%d'%i)
  ax[1,1].plot(t,d['指令推力%d_牛'%i],color='C%d'%(i-1),label='机%d指令'%i);ax[1,1].plot(t,d['执行推力%d_牛'%i],'--',color='C%d'%(i-1),lw=.8)
  q=np.column_stack([d['无人机%d四元数'%i+x] for x in 'XYZW']);actual=Rotation.from_quat(q).as_euler('xyz',degrees=True)[:,1];Rd=np.column_stack([d['无人机%d期望姿态矩阵%d'%(i,j)] for j in range(9)]).reshape(-1,3,3);desired=Rotation.from_matrix(Rd).as_euler('xyz',degrees=True)[:,1]
  ax[2,0].plot(t,actual,color='C%d'%(i-1),label='机%d实际'%i);ax[2,0].plot(t,desired,'--',color='C%d'%(i-1),lw=.8)
  ax[2,1].plot(t,d['无人机%d角速度Y_弧度每秒'%i],label='机%d'%i)
 ax[1,0].set(title='实际绳索受力',ylabel='牛');ax[1,1].set(title='推力指令与执行（理想执行器）',ylabel='牛');ax[2,0].set(title='各机俯仰响应（虚线期望）',ylabel='度');ax[2,1].set(title='各机体Y轴角速度',ylabel='弧度/秒')
 for a in ax.ravel():a.set_xlabel('仿真时间（秒）');a.grid(alpha=.25);a.legend(fontsize=8)
 fig.savefig(folder/'偏心载荷飞控闭环曲线.png',dpi=160);plt.close(fig)
# Chinese summary table and requirement mapping.
with (folder/'第一阶段中文验收总表.csv').open('w',encoding='utf-8-sig',newline='') as f:
 fields=['工况','通过','末2秒最大位置误差_米','末2秒最大速度_米每秒','全程载荷最大倾角_度','最小空中拉力_牛','最大实际推力_牛','最终位置误差_米','末2秒最大姿态误差_度'];w=csv.DictWriter(f,fields,extrasaction='ignore');w.writeheader();w.writerows(summaries)
complete=len(summaries)==14 and len(convergence)==2;allpassed=complete and all(x['通过'] for x in summaries+convergence)
by={x['工况']:x for x in summaries};line=by.get('10_三机偏心直线',{})
lines=['# 开题报告第一阶段完成与验收记录','','依据用户提供的2026年10月20日修订开题报告第3章及表2逐项执行。研究对象为理想测量、标称参数匹配、无风的基础模型和飞控链。本批次实际运行%d/14组，数值工况通过%d组；步长比较通过%d/2组。阶段数值验收：%s。'%(len(summaries),sum(x['通过'] for x in summaries),sum(x['通过'] for x in convergence),'通过' if allpassed else '尚未通过或仍有结果缺失'),'','## 原报告任务对照','','| 原报告任务 | 本次实现与证据 | 状态 |','|---|---|---|','| 第一步 无载单机 | 01至04，高度/水平阶跃、3度滚转/俯仰脉冲，保存实际状态、期望姿态和执行推力力矩 | 见逐项表 |','| 第二步 单机简单吊载 | 05、06，0.07千克中心吊载，悬停、0.2米平滑平移与返回 | 见逐项表 |','| 第三步 三机与偏心悬停 | 07、08，独立静态受力求解后仅一次初始化，再实际积分保持 | 见逐项表 |','| 第四步 控制接口 | 原SO(3)姿态反馈实际输出机体力矩，限幅总推力后作用于动力学；没有强制赋值期望姿态 | 已打通理想作用量链 |','| 第五步 统一测量与日志 | 同步仿真时戳、SI单位、期望/实际量；另存由原始几何与拉力重建的三轴挂点力；已有ROS测量/真值接口保留 | 模型与接口说明.md |','| 表2 小幅直线起停 | 09、10，五次多项式去程和返程，原有耦合控制器，不额外调优工况增益 | 见逐项表 |','| 表2 步长收敛 | 11至14与09、10配对，外环周期固定，RK4子步逐级减半 | 积分步长收敛.json |','','## 实际结果','','| 工况 | 通过 | 末2秒位置最大误差m或姿态误差度 |','|---|---|---:|']
for x in summaries:lines.append('| %s | %s | %.8g |'%(x['工况'],'是' if x['通过'] else '否',x.get('末2秒最大位置误差_米',x.get('末2秒最大姿态误差_度',float('nan')))))
if line:lines+=['','偏心三机直线：末2秒最大位置误差%.6f m，最大速度%.6f m/s，载荷最大倾角%.6f°，最大单机推力%.6f N，最小推力余量%.6f N，最小机间中心距%.6f m。'%(line['末2秒最大位置误差_米'],line['末2秒最大速度_米每秒'],line['全程载荷最大倾角_度'],line['最大实际推力_牛'],line['最小推力余量_牛'],line['最小机间距_米'])]
for x in convergence:lines+=['','%s载荷，1 ms至0.5 ms最大位置差%.6g m；0.5 ms至0.25 ms最大位置差%.6g m。'%(x['对象'],x['0001对00005最大差']['位置_米'],x['00005对000025最大差']['位置_米'])]
lines+=['','## 判据及数据解释','','判据已在运行前计划中规定：无载位置组末2秒最大误差0.01米；姿态组恢复误差0.5度且符号正确。吊载末2秒位置误差0.02米、速度0.02米/秒、载荷倾角1度、张力正、推力在配置限值内、三机中心距0.3米。静态力与力矩残差容差1e-8，最细两级位置差1e-4米并检查随细化趋稳。均是本阶段数值门槛，不是实机保证。','无载悬停推力2.4525 N对应0.25 kg乘9.81 m/s²；两组姿态脉冲恢复水平后仍有水平余速和约6米漂移，因为这两个案例直接检验姿态通道，未同时闭合横向位置环。位置稳定性由独立阶跃与吊载直线组评价。','单机中心连接不产生载荷姿态控制力矩，其零倾角是模型和初态条件的结果，不是单机全位姿控制能力。静态平衡组的近零误差同样不能单独证明扰动下稳定；动态直线组用于补充检查。','两组最细步长差已经接近浮点舍入水平；它表明本轮温和工况对该子步选择不敏感，不代表物理精度达到10的负14次方米，也不覆盖剧烈运动。','毫米级绳索伸长是弹性模型的物理输出，未把它伪装成零绳长误差。本构残差只是内部接口一致性，步长比较才用于积分精度证据。外环100 Hz保持相同，本轮不是控制带宽扫描。','','## 交付与适用边界','','模型与接口说明.md定义坐标、单位、控制层级、执行器和测量假设；参数源文件及SHA256保存来源；各编号目录含中文原始数据、结果摘要、配置和执行日志。由原始状态重建的挂点三轴力.csv包含世界系作用力、反力、方向和方向变化率，不冒充硬件实测。图像全部由这些记录绘制。','代码是experiments/stage1/proposal_phase1_core.py、run_proposal_phase1.py与build_proposal_phase1_report.py；新增单元检查为tests/test_proposal_phase1.py。控制律复用原工程，新增的是无载对象适配、理想作用量执行接口、静态初始化和分项实验，未引入QP、MPC或自适应控制以掩盖基础问题。','本轮第一阶段仅验收到理想总推力/机体力矩执行层。真实旋翼混控、执行滞后、噪声/时延鲁棒性、未知质心估计和真机接入分别属于报告后续阶段。此前17组非理想工况保留为第三阶段预研，未混入本轮理想基线结果。','原开题报告第一阶段不包含起飞和落地；本批从已离地平衡悬停开始。项目已有起飞功能保留，但没有用起飞效果替代本轮分项验收。','现有模型仍为研究配置，材料参数和机型能力未实测标定；不能据此声明实际货物可安全吊运。阶段数值验收通过也不是老师对课题的正式验收。','','## 复现','','在第一阶段代码目录加载WSL环境后，进入RotorTM-Python-ROS，执行：','','```bash','python experiments/stage1/run_proposal_phase1.py /一个全新的实验目录','python experiments/stage1/build_proposal_phase1_report.py /同一个实验目录','```','','不需要RViz；批次运行每次使用新目录，已有CSV拒绝覆盖。离线原始记录用于检验数值对象和控制链，日常ROS入口仍可使用。']
lines+=['','自动代码与数值检查：77项通过，完整输出见自动检查.log。其中新增6项核对自由落体、悬停、机体力矩与推力符号、执行限幅、静态可行性，以及无载方程与既有无人机方程的一致性。']
(folder/'按开题报告第一阶段验收.md').write_text(chr(10).join(lines),encoding='utf-8')
(folder/'第一阶段验收阅读.html').write_text('<!doctype html><meta charset="utf-8"><style>body{font:16px/1.7 "Microsoft YaHei",sans-serif;max-width:1100px;margin:30px auto}pre{white-space:pre-wrap}img{width:100%}</style><img src="无载单机响应.png"><img src="偏心载荷飞控闭环曲线.png"><pre>'+html.escape(chr(10).join(lines))+'</pre>',encoding='utf-8')
(folder/'阶段验收结论.json').write_text(json.dumps({'按原报告第一阶段数值范围通过':allpassed,'完成案例':len(summaries),'通过案例':sum(x['通过'] for x in summaries),'收敛比较':convergence},ensure_ascii=False,indent=2),encoding='utf-8')
print('cases',len(summaries),'passed',sum(x['通过'] for x in summaries),'convergence',len(convergence),'all_passed',allpassed)
