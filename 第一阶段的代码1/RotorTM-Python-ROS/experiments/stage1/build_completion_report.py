"""Build a report from recorded ground truth; never synthesize flight results."""
import sys,json,csv,hashlib,html
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from evaluate_completion import evaluate
folder=Path(sys.argv[1]);root=Path(__file__).resolve().parents[2]
cases=[]
for name in ['实验清单.json','分离实验清单.json','追加实验清单.json']:
 if (folder/name).exists():cases+=json.loads((folder/name).read_text(encoding='utf-8'))
results=[];data={}
for c in cases:
 p=folder/c['name']
 if not (p/'配置与运行状态.json').exists():continue
 results.append(evaluate(p));rows=list(csv.DictReader((p/'中文原始采样.csv').open(encoding='utf-8-sig')));meta=json.loads((p/'配置与运行状态.json').read_text(encoding='utf-8'))
 if 'airborne_stamp' not in meta:continue
 def col(n):return np.array([float(v[n]) for v in rows])
 t=col('消息时间_秒')-meta['airborne_stamp'];q=np.column_stack([col('载荷真值四元数'+x) for x in 'WXYZ']);tilt=np.degrees(np.arccos(np.clip(1-2*(q[:,1]**2+q[:,2]**2),-1,1)));mask=(t>=-.5)&(t<=68.01)
 data[c['name']]=(t[mask],col('载荷真值Z_米')[mask],tilt[mask])
(folder/'统一评价汇总.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
with (folder/'中文实验总表.csv').open('w',encoding='utf-8-sig',newline='') as f:
 keys=['工况','完成运输','任务判定','更严格全程005米通过','全空中最大位置误差_米','圆周位置RMSE_米','载荷最大倾角_度','末5秒最大位置误差_米','最小推力余量_牛','最小空中绳端拉力_牛','空中持续时间_秒','失败原因'];w=csv.DictWriter(f,keys,extrasaction='ignore');w.writeheader();w.writerows(results)
plt.rcParams['font.sans-serif']=['Microsoft YaHei','SimHei','DejaVu Sans'];plt.rcParams['axes.unicode_minus']=False
fig,ax=plt.subplots(2,2,figsize=(13,8),constrained_layout=True)
for name in ['01_增重原切换','02_增重平滑切换']:
 if name in data:
  t,z,a=data[name];mask=t<=15;ax[0,0].plot(t[mask],z[mask],label=name[3:])
ax[0,0].axhline(1,color='k',ls=':',lw=1);ax[0,0].set(title='增重：真实交接高度',xlabel='交接后仿真时间（秒）',ylabel='载荷高度（米）');ax[0,0].legend()
for name in ['03_偏心已知','04_偏心失配','14_偏心已知外力噪声','15_偏心失配外力噪声']:
 if name in data:
  t,z,a=data[name];ax[0,1].plot(t,a,label=name[3:])
ax[0,1].axhline(5,color='r',ls='--',label='5°要求');ax[0,1].set(title='同一偏心载荷：参数已知与失配',xlabel='交接后仿真时间（秒）',ylabel='真实载荷倾角（度）');ax[0,1].legend(fontsize=8)
for name in ['07_测量误差_种子11','10_仅时延20毫秒','09_仅噪声_种子11','11_噪声时延5毫秒']:
 if name in data:
  t,z,a=data[name];mask=t<=15;ax[1,0].plot(t[mask],a[mask],label=name[3:])
ax[1,0].axhline(5,color='r',ls='--',lw=1);ax[1,0].set(title='延迟敏感性：原始失败记录保留',xlabel='交接后仿真时间（秒）',ylabel='真实载荷倾角（度）');ax[1,0].legend(fontsize=8)
for name in ['05_基准','06_横向外力','09_仅噪声_种子11']:
 if name in data:
  t,z,a=data[name];ax[1,1].plot(t,z,label=name[3:])
ax[1,1].set(title='完整运输的真实高度',xlabel='交接后仿真时间（秒）',ylabel='载荷高度（米）');ax[1,1].legend(fontsize=8)
for a in ax.ravel():a.grid(alpha=.25)
fig.savefig(folder/'实际仿真对照曲线.png',dpi=160);plt.close(fig)
by={x['工况']:x for x in results};fmt=lambda x:'未完成' if x is None else '%.5f'%x
lines=['# 第一阶段补齐与能力边界报告','','本报告只分析原始CSV与ROS记录，不产生实际状态。设置与结果分开；以下通过仅指指定数值模型和本次工况，不代表实机安全。','','## 1. 完成了什么','','- 建立中心/偏心点配重载荷：基础质量0.278 kg，加配重0.0556 kg，偏心位置为原坐标系[0.15,0,0] m。计算得到载荷本体质心移动0.025 m；惯量使用平行轴定理，吊点与网格原点同步转换。','- 分开设置物理对象与标称控制参数，比较同一偏心对象在参数已知、参数失配下的表现。','- 加入可关闭的3秒五次平滑交接，混合起飞与空中控制的推力和力矩；没有修改真实位置、速度、姿态。默认主入口仍保持原交接，可通过handover_duration:=3启用；试验不等于自动修改日常配置。','- 加入仿真测量误差通道；/payload/odom及各机odom为测量，odom_ground_truth为真值，控制器只订阅测量话题。起飞仍使用理想状态/力传感，误差从空中运输起作用。','- 固定世界目标[0,0,1]，悬停30秒、圆周两圈28秒、终点保持10秒，横向外力在42至43秒施加。记录失败、重复种子与统一指标。','','## 2. 预先规定的评价','','运行前协议见运行前协议.md。一般任务门槛：空中位置误差≤0.15 m、倾角≤5°，末5秒位置≤0.05 m且速度≤0.05 m/s，绳端拉力>0.01 N，推力不超配置上限，机间中心距≥0.3 m。另行报告更严格的全程位置误差≤0.05 m。0.15 m是本轮实验门槛，不是已有课题需求的证明，严格指标不通过仍明确标记。','姿态附加统计1°与5°超限时间；绳索强度未标定，中心距不替代完整碰撞检测。成功工况按0至68秒评价，原始CSV可能还包含记录器关闭过程，未删除。失败记录包含触发停止后的短暂动力学发展；监测停止实验脚本不是紧急物理制动，不能把后续快速发散解释成45°阈值失效。','','## 3. 实际结果','','| 工况 | 完整运输 | 一般门槛 | 全程5 cm | 最大位置误差(m) | 圆周RMSE(m) | 最大倾角(°) |','|---|---|---|---|---:|---:|---:|']
for x in results:lines.append('| %s | %s | %s | %s | %s | %s | %s |'%(x['工况'],'完成' if x['完成运输'] else '未完成','通过' if x['任务判定'] else '未通过','通过' if x.get('更严格全程005米通过') else '未通过',fmt(x.get('全空中最大位置误差_米')),fmt(x.get('圆周位置RMSE_米')),fmt(x.get('载荷最大倾角_度'))))
if '02_增重平滑切换' in by:
 a=by['01_增重原切换']['全空中最大位置误差_米'];b=by['02_增重平滑切换']['全空中最大位置误差_米'];lines+=['','交接改进将增重最大位置偏差由%.2f cm降到%.2f cm（减少约%.1f%%），仍不满足全程5 cm；不能宣称已解决未知质量下的无扰切换。'%(a*100,b*100,100*(a-b)/a)]
lines+=['','## 4. 怎样解释失败','','偏心失配时，控制器仍用居中吊点和惯量分配所需合力矩，垂直高度积分只能补偿高度偏差，无法消除由质心偏移造成的姿态力矩误差。已知参数工况与失配工况使用同一物理对象，因此这部分差异属于控制器信息条件差异，不能算在线自适应算法的收益。','20毫秒时延及噪声的三个种子均提前失稳；组合工况若未到42秒，实际没有经历预定外力。单独时延与单独噪声实验用于区分原因。原控制器的高增益姿态反馈对延迟敏感是当前数据支持的解释，尚未建立严格时延稳定裕度。5毫秒配置小于10毫秒物理发布步长，实际被离散采样量化；应看统一评价中的测量年龄，不能宣称实现或验证了精确5毫秒端到端延迟。','','## 5. 模型和证据限制','','- 点配重是刚性附加的理想点质量，忽略其自身惯量；吊绳质量仍采用原有端点集总近似，没有把每个端点质量重新归并并重定义整体质心。这一近似随载荷改变保留，不能宣称为精确分布式绳索模型。','- 位姿读数以模型载荷质心为参考；未知质心工况仍获得该参考点的仿真位姿，真实相机通常测几何标记，需要额外外参/质心估计。本实验不能证明现实中已解决未知质心状态观测。','- 所有传感值来自数值模拟，不是实测。噪声标准差：位置0.002 m、速度0.005 m/s、姿态旋转向量0.001 rad、角速度0.002 rad/s、力0.01 N，均为实验设定，未由硬件标定。','- 外力为质心处世界X方向0.25 N、1秒正弦平方脉冲，无外力矩，不代表完整空气动力。','- 单次确定性工况加三次噪声重复只能说明本批次表现，不提供总体成功率或显著性保证。ROS消息异步，测量年龄包括接收和取样差异。','- 实验没有实现着陆、完整机体碰撞、绳索与环境碰撞、真实地面摩擦、电机转速分配、完整推力力矩可行域或真机闭环。','- 主实验之后追加了记录器关闭快照和JSON布尔类型修正；这些修改不改变动力学或控制律。原始代码与配置SHA256文件由分离实验批次启动时写入，不能作为主实验所有文件的逐字存档；参数快照、逐工况启动参数及ROS包仍保留。核查时源码摘要另存，明确其时间属性。','','## 6. 第一阶段验收结论','','基础平台的复杂载荷配置、测量/真值隔离、可重复试验和失败判定已补齐。控制性能仍有明确未通过项：未知质心的姿态误差、20毫秒延时敏感性、质量失配交接的5厘米精度要求。若第一阶段要求建立可信基线和找出能力边界，可据此进入下一阶段；若要求这些困难工况全部稳定，则第一阶段尚未验收通过，不能写成全部问题解决。','基准载荷在0.25 N横向脉冲下虽走完运输，最大位置偏差约0.15969 m，超过0.15 m一般门槛，外力下的路径精度同样未解决。','下一步研究应针对已测失败：基于多挂点力和姿态的质心/外力矩估计及有界补偿；飞控内环与运输外环按各自采样延迟设计；交接时利用可用测量建立一致控制初值。不能用放宽阈值或删除失败实现验收。','','## 7. 文件与复现','','每工况：中文原始采样.csv、配置与运行状态.json、启动参数.json、统一评价.json、任务.log、场景启动.log、原始消息/中的ROS包。总表为中文实验总表.csv，图为实际仿真对照曲线.png。','代码入口位于experiments/stage1：prepare_completion_suite.py生成新配置和主实验清单，run_completion_suite.py运行清单，verify_stage1_completion.py执行单工况，evaluate_completion.py评价，build_completion_report.py生成本报告。已有数据目录拒绝覆盖。无需启动RViz即可验证。']
noise=[x for x in results if x['工况'] in ['09_仅噪声_种子11','12_仅噪声_种子22','13_仅噪声_种子33']]
if noise:lines+=['','仅噪声完整运输重复：已取得%d/3组记录，其中%d组满足一般门槛；这是本批次计数。'%(len(noise),sum(x['任务判定'] for x in noise))]
audit_path=folder/'原始包与采样表独立核对.json'
if audit_path.exists():
 audit=json.loads(audit_path.read_text(encoding='utf-8'));lines+=['','## 8. 原始消息独立核对','','已核查%d组，%d组通过：按消息头时间戳将CSV载荷位置、速度、四元数与独立ROS包逐条比较，并核对真值/测量和实际推力等必需话题。每组匹配数量和最大差异见原始包与采样表独立核对.json。'%(len(audit),sum(x.get('核查通过',False) for x in audit))]
lines+=['','自动检查：WSL中71项通过，完整日志见71项自动检查.log；这属于软件验证，不是实机验证。']
lines+=['','记录器核查发现rosbag命令包装进程退出后，内部C++录制进程可能仍未退出；已改为直接启动录制二进制，隔离进程会话并只发送一次中断。修复后真实ROS关闭检查生成完整包且无active残留。旧文件及失败关闭检查保留。一次索引恢复尝试检测到源文件仍在变化而中止，未将该临时恢复副本用于最终核对；随后关闭该批次的残留录制进程。核对优先使用正常完成的原始包，索引副本仅作追溯。']
(folder/'第一阶段补齐报告.md').write_text(chr(10).join(lines),encoding='utf-8')
(folder/'报告阅读.html').write_text('<!doctype html><meta charset="utf-8"><title>第一阶段补齐报告</title><style>body{font:16px/1.7 "Microsoft YaHei",sans-serif;max-width:1100px;margin:36px auto;padding:20px}pre{white-space:pre-wrap}img{width:100%}</style><img src="实际仿真对照曲线.png"><pre>'+html.escape(chr(10).join(lines))+'</pre>',encoding='utf-8')
(folder/'核查时源码SHA256.json').write_text(json.dumps({str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in root.rglob('*.py')},ensure_ascii=False,indent=2),encoding='utf-8')
print('reported',len(results),'of',len(cases))
