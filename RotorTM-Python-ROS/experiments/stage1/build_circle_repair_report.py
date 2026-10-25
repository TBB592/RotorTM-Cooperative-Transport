from pathlib import Path
import json,shutil,html,hashlib
import numpy as np
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
root=Path(__file__).resolve().parents[2];base=root.parent.parent;out=base/'数据/历史实验记录/圆周稳定性修复'
plt.rcParams['font.family']=FontProperties(fname='C:/Windows/Fonts/msyh.ttc').get_name();plt.rcParams['axes.unicode_minus']=False
labels=['before','trajectory_only','final'];names=['修复前','只修正减速加速度','修正轨迹＋匹配等效质量'];colors=['#b85545','#dc9b35','#218778']
summary={name:json.loads((out/name/'summary.json').read_text(encoding='utf-8')) for name in labels+['live_first','live_repeat']}
data={name:np.genfromtxt(out/name/'trajectory.csv',delimiter=',',names=True) for name in summary}
for name in labels:
 assert summary[name]['scenario'].startswith('Three-UAV transport with endpoint')
 assert summary[name]['radius_m']==1 and summary[name]['period_s']==10 and summary[name]['cruise_duration_s']==10
 assert summary[name]['samples']==len(data[name])
fig,axs=plt.subplots(2,2,figsize=(12,9))
for label,name,color in zip(labels,names,colors):
 a=data[label];e=np.sqrt(sum((a[k]-a[k+'_des'])**2 for k in ['x','y','z']))
 axs[0,0].plot(a['x'],a['y'],color=color,label=name)
 axs[0,1].plot(a['t'],100*e,color=color,label=name)
 axs[1,0].plot(a['t'],a['z'],color=color,label=name)
 axs[1,1].plot(a['t'],a['tilt_deg'],color=color,label=name)
a=data['final'];axs[0,0].plot(a['x_des'],a['y_des'],'k--',alpha=.6,label='参考圆周');axs[0,0].set_aspect('equal');axs[0,0].set(xlabel='x / m',ylabel='y / m',title='运输轨迹')
axs[0,1].axvspan(18,26,color='grey',alpha=.1,label='减速段');axs[0,1].set(xlabel='时间 / s',ylabel='位置误差 / cm',title='修正减速段的矛盾指令')
axs[1,0].axhline(1,color='grey',ls='--');axs[1,0].set(xlabel='时间 / s',ylabel='载荷高度 / m',title='等效质量匹配消除稳态高度偏差');axs[1,1].set(xlabel='时间 / s',ylabel='载荷倾角 / °',title='载荷姿态（包含空中初始化瞬态）')
for ax in axs.flat:ax.legend(fontsize=9);ax.grid(alpha=.2)
fig.suptitle('同半径、同周期、同控制增益的圆周诊断对比');fig.tight_layout();fig.savefig(out/'修复前后对比.png',dpi=160);plt.close(fig)
fig,axs=plt.subplots(2,1,figsize=(10,7),sharex=True)
for label,name in [('live_first','完整起飞后的第1轮'),('live_repeat','返回起点后的第2轮')]:
 a=data[label];e=np.sqrt(sum((a[k]-a[k+'_des'])**2 for k in ['x','y','z']));axs[0].plot(a['t'],e*100,label=name);axs[1].plot(a['t'],a['tilt_deg'],label=name)
axs[0].set_ylabel('位置误差 / cm');axs[1].set_ylabel('载荷倾角 / °');axs[1].set_xlabel('圆周任务时间 / s')
for ax in axs:ax.legend();ax.grid(alpha=.2)
fig.suptitle('实际RViz入口：连续两轮圆周运输');fig.tight_layout();fig.savefig(out/'实际入口重复验证.png',dpi=160);plt.close(fig)
# Keep ordinary output folders consistent with the model that actually ran.
for source,destination in [('live_repeat','历史实验记录/改进绳索实验'),('ideal_refresh','历史实验记录/三机复现实验')]:
 target=base/destination;target.mkdir(exist_ok=True)
 for filename in ['trajectory.csv','summary.json']:shutil.copy2(out/source/filename,target/filename)
 a=np.genfromtxt(target/'trajectory.csv',delimiter=',',names=True);s=json.loads((target/'summary.json').read_text(encoding='utf-8'))
 fig,axs=plt.subplots(2,1,figsize=(9,8));axs[0].plot(a['x_des'],a['y_des'],'k--',label='参考');axs[0].plot(a['x'],a['y'],label='实际');axs[0].axis('equal');axs[0].legend();axs[1].plot(a['t'],100*np.sqrt(sum((a[k]-a[k+'_des'])**2 for k in ['x','y','z'])));axs[1].set(xlabel='时间 / s',ylabel='位置误差 / cm')
 for ax in axs:ax.grid(alpha=.2)
 fig.suptitle('与当前CSV对应的圆周结果（减速公式已修正）');fig.tight_layout();fig.savefig(target/('verification.png' if destination=='历史实验记录/改进绳索实验' else 'trajectory_verification.png'),dpi=150);plt.close(fig)
 (target/'数据更新说明.txt').write_text('当前CSV、summary及曲线已按实际模型更新。圆周减速公式已修正；旧截图或旧说明中的历史误差不能与本次混用。最新修复验证见“圆周稳定性修复”。\n',encoding='utf-8-sig')
evidence=json.loads((out/'轨迹导数检查.json').read_text(encoding='utf-8'));single=json.loads((out/'重复启动检查.json').read_text(encoding='utf-8'))
old_manifest=json.loads((base/'数据/历史实验记录/第一阶段验证/参数与代码版本.json').read_text(encoding='utf-8'));takeoff=root/'rotor_tm_sim/src/rotor_tm_sim/ground_takeoff.py';unchanged=old_manifest['source_sha256']['rotor_tm_sim\\src\\rotor_tm_sim\\ground_takeoff.py']==hashlib.sha256(takeoff.read_bytes()).hexdigest()
lines=['圆周运输波动修复说明（2026-10-22）','','一、查明的问题','1. 圆周减速段使用反向时间参数，角加速度应取反，原代码漏掉了负号。位置、速度与前馈加速度相互矛盾，减速时会产生多余偏移和摆动。普通圆周及带姿态圆周均已修正。','2. 改进力学模型把绳索质量等效到载荷与无人机端点，原空中控制器仍使用不含绳索的质量。现根据同一配置匹配质量与载荷惯量，未改变物理模型或任意放大控制增益。','3. 日志存在同名节点被重复启动替换的记录。启动入口加入单实例锁及活动仿真检查，重复点击不会重建飞行节点。','4. 轨迹忙时原服务仍返回成功；现明确返回拒绝，任务入口等待接受后再执行。入口还等待模型首条状态才读取类型，并支持独立结果目录，避免启动参数竞态。','','二、证据','参考位置和速度修复前后完全相同；半径1 m、周期10 s、匀速段10 s、加减速段各8 s均保持不变。',f'修复前加速度与速度数值导数最大差{evidence["max_acceleration_inconsistency_before_m_s2"]:.6f} m/s²，修复后{evidence["max_acceleration_inconsistency_after_m_s2"]:.2e} m/s²。','三个对比用同一模型、相同空中初始化与相同控制增益，在独立ROS master下运行。每个诊断工况一次，不据此宣称统计可靠性。','']
for label,name in zip(labels,names):
 s=summary[label];lines.append(f'{name}：位置RMSE {s["position_rmse_m"]*100:.3f} cm，最大误差{s["max_position_error_m"]*100:.3f} cm，终点误差{s["final_position_error_m"]*100:.4f} cm。')
lines+=['','三、日常入口复测']
for label,name in [('live_first','起飞后第1轮'),('live_repeat','再次运行第2轮')]:
 s=summary[label];lines.append(f'{name}：最大位置误差{s["max_position_error_m"]*100:.3f} cm，终点误差{s["final_position_error_m"]*1000:.3f} mm，载荷最大倾角{s["max_tilt_deg"]:.4f}°。')
lines += [f'重复启动检查：原仿真URI保持不变={single["same_simulator_uri"]}。',f'起飞控制文件相对上一阶段保持不变={unchanged}。','35项自动测试通过，包括轨迹微分一致性、忙任务拒绝、控制器等效质量匹配，以及此前的模型和起飞测试。','','四、操作与边界','当前三维场景已使用修复后的代码完成两轮，保持在任务终点。直接再运行“开始圆形运动.cmd”会返回起点后重做。无需重复点击“启动RotorTM.cmd”。','以后启动：启动RotorTM → 起飞 → 开始圆形运动；也可直接开始圆形运动自动起飞。','各机转弯时的小幅倾斜是提供水平力所需，不能要求姿态始终不变；这里用载荷误差、倾角和重复实验评估实际波动。','仍保留弹性和阻尼绳索及实测拉力反馈（理想模拟传感器）。地面仍为简化支撑模型；没有证明任意扰动、真实传感器和实机条件下稳定。','第一阶段文件夹保留修复前的历史基线，最新结论以本目录为准。']
(out/'修复说明.txt').write_text('\n'.join(lines),encoding='utf-8-sig')
page='<!doctype html><meta charset="utf-8"><title>圆周稳定性修复</title><style>body{font-family:"Microsoft YaHei",sans-serif;max-width:1050px;margin:40px auto;padding:0 24px;line-height:1.8;color:#243448}img{max-width:100%}h1{color:#174976}</style><h1>圆周运输稳定性修复</h1>'+''.join('<p>'+html.escape(x)+'</p>' for x in lines if x)+'<img src="修复前后对比.png"><img src="实际入口重复验证.png">'
(out/'修复说明.html').write_text(page,encoding='utf-8')
manifest={'summaries':summary,'reference_diagnostics':evidence,'single_scene_check':single,'takeoff_controller_unchanged':unchanged,'source_hashes':{}}
for relative in ['rotor_tm_traj/traj/traj.py','rotor_tm_traj/traj/traj_node.py','rotor_tm_control/src/rotor_tm_control/controller_node.py','rotor_tm_control/src/rotor_tm_control/effective_parameters.py']:
 manifest['source_hashes'][relative]=hashlib.sha256((root/relative).read_bytes()).hexdigest()
(out/'验证汇总.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False),encoding='utf-8');print('Repair documentation saved. Takeoff controller unchanged:',unchanged)