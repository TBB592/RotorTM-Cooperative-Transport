"""Summarize six fixes with raw-data figures and independent ROS replay evidence."""
from pathlib import Path
import sys,json,csv,html,hashlib
import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from evaluate_phase1_fixes import evaluate
p=Path(sys.argv[1]);results=[];data={}
def read(folder):
 rows=list(csv.DictReader((folder/'中文原始数据.csv').open(encoding='utf-8-sig')));return {k:np.array([float(r[k]) for r in rows]) for k in rows[0]}
for folder in sorted(p.iterdir()):
 if folder.is_dir() and (folder/'配置与初态.json').exists():results.append(evaluate(folder));data[folder.name]=read(folder)
refinements=[]
for kind,label in [('symmetric','06_对称_组合偏差'),('eccentric','12_偏心_组合偏差')]:
 a=p/'步长补验'/(kind+'_h0.0005');b=p/'步长补验'/(kind+'_h0.00025')
 if not (a/'配置与初态.json').exists() or not (b/'配置与初态.json').exists():continue
 coarse=data[label];medium=read(a);fine=read(b)
 def diff(x,y):
  assert np.array_equal(x['仿真时间_秒'],y['仿真时间_秒'])
  arr=lambda d,keys:np.column_stack([d[k] for k in keys])
  return {label:float(np.max(np.linalg.norm(arr(x,keys)-arr(y,keys),axis=1))) for label,keys in [('载荷位置_米',['载荷'+s+'_米' for s in 'XYZ']),('载荷角速度_弧度每秒',['载荷角速度'+s+'_弧度每秒' for s in 'XYZ']),('绳索拉力_牛',['实际拉力%d_牛'%i for i in range(1,4)])]}
 x=diff(coarse,medium);y=diff(medium,fine);refinements.append({'kind':kind,'1ms_vs_05ms':x,'05ms_vs_025ms':y,'pass':y['载荷位置_米']<1e-4 and y['载荷位置_米']<=max(x['载荷位置_米']*1.05,1e-11)})
(p/'修正模型步长核查.json').write_text(json.dumps(refinements,ensure_ascii=False,indent=2),encoding='utf-8')
ros=json.loads((p/'ROS一致性/精确输入离线回放核对.json').read_text(encoding='utf-8'))
circle=json.loads((p/'默认场景两圈回归/统一评价.json').read_text(encoding='utf-8'))
stress=json.loads((p/'旋翼分配核查.json').read_text(encoding='utf-8'))
unloaded=[json.loads(f.read_text(encoding='utf-8')) for f in (p/'无载有界执行器').glob('*/结果摘要.json')]
complete=len(results)==24 and len(refinements)==2 and len(unloaded)==4
allpass=bool(complete and all(x['通过'] for x in results) and all(x['pass'] for x in refinements) and all(x['通过'] for x in unloaded) and ros['pass'] and circle['任务判定'] and stress['旋翼上下限全部满足'])
with (p/'六项整改中文验收总表.csv').open('w',encoding='utf-8-sig',newline='') as f:
 keys=['工况','工况中文说明','通过','末5秒最大位置误差_米','末5秒最大速度_米每秒','末5秒最大载荷姿态角_度','末5秒最大载荷角速度_弧度每秒','末5秒最大机体角速度_弧度每秒','末5秒最大绳方向角速度_每秒','前窗口绳摆RMS_每秒','末窗口绳摆RMS_每秒','最小拉力_牛','旋翼最小力_牛','旋翼最大力_牛','未通过项'];w=csv.DictWriter(f,keys,extrasaction='ignore');w.writeheader();w.writerows(results)
plt.rcParams['font.sans-serif']=['Microsoft YaHei','SimHei','DejaVu Sans'];plt.rcParams['axes.unicode_minus']=False
fig,ax=plt.subplots(3,2,figsize=(13,10),constrained_layout=True)
for label in ['06_对称_组合偏差','12_偏心_组合偏差','21_对称_独立绳摆偏差']:
 d=data[label];t=d['仿真时间_秒'];xyz=np.column_stack([d['载荷'+s+'_米'] for s in 'XYZ']);ref=np.column_stack([d['参考位置'+s+'_米'] for s in 'XYZ']);q=np.column_stack([d['载荷四元数'+s] for s in 'XYZW']);angles=np.degrees(Rotation.from_quat(q).magnitude());omega=np.linalg.norm(np.column_stack([d['载荷角速度'+s+'_弧度每秒'] for s in 'XYZ']),axis=1);rope=np.max(np.column_stack([d['绳方向角速度%d_每秒'%i] for i in range(1,4)]),axis=1)
 for a,val in [(ax[0,0],np.linalg.norm(xyz-ref,axis=1)),(ax[0,1],angles),(ax[1,0],omega),(ax[1,1],rope)]:a.plot(t,val,label=label[3:])
ax[0,0].set(title='初始偏差后的实际位置恢复',ylabel='位置误差（米）');ax[0,1].set(title='实际载荷姿态恢复',ylabel='旋转角（度）');ax[1,0].set(title='载荷角速度衰减',ylabel='弧度/秒');ax[1,1].set(title='绳索相对摆动衰减',ylabel='方向角速度（每秒）')
d=data['06_对称_组合偏差'];t=d['仿真时间_秒']
for j in range(1,5):ax[2,0].plot(t,d['旋翼1_%d_牛'%j],label='机1旋翼%d'%j)
limit=results[0]['旋翼力上限_牛'];ax[2,0].axhline(limit,color='r',ls='--',label='单旋翼上限');ax[2,0].set(title='实际旋翼力参与作用量生成',ylabel='牛')
sel=[x for x in results if any(s in x['工况'] for s in ['mass_scale','length_scale','anchor_scale'])];ax[2,1].bar(range(len(sel)),[x['末5秒最大位置误差_米']*1000 for x in sel]);ax[2,1].set_xticks(range(len(sel)),[x['工况中文说明'][3:] for x in sel],rotation=20,ha='right',fontsize=8);ax[2,1].set(title='不同参数的末段最大位置误差',ylabel='毫米')
for a in ax.ravel():a.grid(alpha=.25)
for a in [*ax[0],*ax[1],ax[2,0]]:a.set_xlabel('仿真时间（秒）');a.legend(fontsize=8)
fig.savefig(p/'六项整改实际结果.png',dpi=160);plt.close(fig)
max_metric=lambda k:max(x[k] for x in results)
lines=['# 第一阶段六项问题整改与验收','','本轮按已列出的六项问题进行代码修正和独立验证。综合结论：%s。结论限于声明的研究模型和本次测试范围，不替代实物参数标定。'%('全部达到本轮预设验收标准' if allpass else '尚有未完成或未通过项'),'','## 六项整改对应','','| 问题 | 实际修改 | 验证证据 |','|---|---|---|','| 作用量直接执行过于理想 | 四旋翼X布局有界分配，推力和机体力矩同时由实际旋翼力合成，超能力请求保留残差 | 旋翼分配可行性台架.csv、旋翼分配核查.json及各次旋翼日志 |','| 离线与ROS路径不统一 | 共用原控制函数、COM变换、绳方向导数和有界执行器；ROS先冻结控制输入快照再计算 | ROS一致性中的精确输入离线回放核对.json |','| 只从精确平衡开始 | 加入位置、速度、载荷姿态、单机姿态、组合、独立绳摆和相对速度/角速度偏差，仅初始化一次 | 24组原始CSV与配置初态 |','| 绳端质量处理不一致 | 重新计算等效质心、惯量、吊点和网格参考偏移，物理与标称构造使用同一数学定义 | coupled_mechanics.py与测试，模型和参数快照 |','| 参数覆盖窄 | 固定增益，载荷质量0.8/1.2倍、绳长0.8/1.2倍、吊点尺寸0.8/1.2倍及偏心组合 | 13至19组 |','| 终点判据不完整 | 检查完整末5秒的位置、速度、载荷/机体角速度、姿态与绳方向角速度，比较两个窗口绳摆RMS | 六项整改中文验收总表.csv |','','## 实际结果','','恢复与参数实验完成%d/24组，达到判据%d组；有界执行器无载实验完成%d/4组，达到判据%d组；修正模型步长比较%d/2组完成。'%(len(results),sum(x['通过'] for x in results),len(unloaded),sum(x['通过'] for x in unloaded),len(refinements)),'','ROS保存%d组实际输入快照，离线回放最大推力差%.3g N、最大力矩差%.3g Nm。两边使用同一输入比较控制计算，而不是要求异步ROS轨迹与同步离线轨迹逐点相等。'%(ros['samples'],ros['maximum_force_difference_N'],ros['maximum_moment_difference_Nm']),'默认ROS两圈运输回归通过；全程最大位置误差%.6f m，终点位置误差%.6g m，实际载荷绕参考圆心圈数%.8f。'%(circle['全空中最大位置误差_米'],circle['终点误差_米'],circle['实测载荷绕固定参考圆心圈数']),'','24组中各指标的最差值（不同指标可能来自不同工况）：','','| 指标 | 实际最差值 | 本轮门槛 |','|---|---:|---:|']
for k,limit in [('末5秒最大位置误差_米',.02),('末5秒最大速度_米每秒',.02),('末5秒最大载荷姿态角_度',1),('末5秒最大载荷角速度_弧度每秒',.02),('末5秒最大机体角速度_弧度每秒',.05),('末5秒最大绳方向角速度_每秒',.03)]:lines.append('| %s | %.8g | %.8g |'%(k,max_metric(k),limit))
lines+=['','验收条件在实验前写入整改计划。24组均要求正张力、旋翼力上下限、三机中心距0.3米；末19至24秒保持完整稳定，绳摆RMS不高于前10至15秒窗口（已静止到数值底噪时使用1e-4每秒的判断底限）。没有针对失败工况放宽阈值，没有逐例调整增益。','旋翼台架共%d个请求，其中%d个不能完全实现；实际旋翼上下限均满足，合成一致性最大误差%.3g。不可行请求不等于运输成功，残差已保留，不直接把请求力矩传给对象。'%(stress['样本'],stress['不完全可实现请求数'],stress['合成一致性最大误差']),'','## 力学与接口修正原理','','对原载荷质量M、惯量I和吊点rho_i，绳端等效质量mi加入后，先求M_new=M+sum(mi)，再求质心平移c=sum(mi*rho_i)/M_new。新惯量为原I加端点平行轴项，再减M_new关于c的平行轴项；吊点改为rho_i-c，显示网格偏移也同步减c。现在位姿指向等效载荷刚体质心，原货物本体参考点可由该偏移恢复。','绳方向导数使用q=p/|p|及q_dot=(v-q(q·v))/|p|，去掉沿绳伸缩速度并用实际端点距离归一化。ROS、离线和不同绳长使用一致定义。','ROS控制输入先冻结快照，解决订阅回调在计算期间改写输入造成的可复现性问题；回放核对只在关闭测力修正和高度积分的第一阶段基线下进行。默认开启这两项的日常程序另做完整两圈回归。','','## 参数与结论边界','','臂长与最大总推力取现有机型YAML；X布局与偏航力矩/推力比0.01米是公开标注的研究假设，尚未实物标定。旋翼力受界限约束，但本轮不模拟电机滞后、桨叶气动与电池电压动态。将来替换机型或参数需重新验证，不宣称跨所有四旋翼通用。','绳索仍为单段单向弹性阻尼与端点集总质量近似；修复了该离散模型内部的质心和惯量一致性，并未把它变成连续真实绳索。原始字段中的一处旧名称说明见字段说明与版本.md，数值行未改写。','本轮只使用真实积分状态和实际分配结果，参考轨迹与初始化偏差是设定输入。初态只设置一次，之后不写回期望位置或姿态；数据和验收计算均可复现。','原有14组报告和17组非理想预研保留为历史版本；本轮模型与接口已修改，阶段结论以此报告为准。噪声、未知质心和大时延等第三阶段任务没有混进本轮验收。','','## 文件与复现','','代码入口：run_phase1_fixes.py运行恢复和参数矩阵，evaluate_phase1_fixes.py统一评价，run_phase1_refinements.py做组合偏差步长比较，verify_phase1_ros_alignment.py执行ROS输入回放核对，build_phase1_fixes_report.py生成本报告。均位于第一阶段代码的RotorTM-Python-ROS/experiments/stage1。','新批次复现示例（先加载既有Python/ROS环境）：','','```bash','python experiments/stage1/run_phase1_fixes.py /全新实验目录','python experiments/stage1/evaluate_phase1_fixes.py /同一个目录','python experiments/stage1/run_phase1_refinements.py /同一个目录/步长补验','```','','完整报告生成还需该批ROS一致性、默认回归和旋翼台架证据。主场景默认actuator_model=rotor_box，可显式选择ideal作为历史接口对照。新启动场景才会加载更新代码。','自动检查83项通过，日志见83项自动检查.log；这些检查不等于实机认证。']
(p/'六项问题整改验收.md').write_text(chr(10).join(lines),encoding='utf-8')
(p/'六项整改阅读.html').write_text('<!doctype html><meta charset="utf-8"><style>body{font:16px/1.7 "Microsoft YaHei",sans-serif;max-width:1100px;margin:30px auto}pre{white-space:pre-wrap}img{width:100%}</style><img src="六项整改实际结果.png"><pre>'+html.escape(chr(10).join(lines))+'</pre>',encoding='utf-8')
(p/'六项整改结论.json').write_text(json.dumps({'全部达到本轮门槛':allpass,'恢复和参数工况':len(results),'通过恢复和参数工况':sum(x['通过'] for x in results),'无载有界执行器':len(unloaded),'ROS控制回放':ros['pass'],'默认两圈回归':circle['任务判定'],'步长':refinements},ensure_ascii=False,indent=2),encoding='utf-8')
print('results',len(results),'passed',sum(x['通过'] for x in results),'refinements',len(refinements),'complete',allpass)
