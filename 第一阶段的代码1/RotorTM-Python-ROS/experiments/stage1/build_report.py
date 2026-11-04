from pathlib import Path
import json,csv,hashlib,html
import numpy as np
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
root=Path(__file__).resolve().parents[2];base=root.parent.parent;out=base/'数据/历史实验记录/第一阶段验证'
plt.rcParams['font.family']=FontProperties(fname='C:/Windows/Fonts/msyh.ttc').get_name();plt.rcParams['axes.unicode_minus']=False
cases=['ideal_baseline','hybrid_open','hybrid_feedback'];names=['理想绳索＋原控制器','改进绳索＋原控制器','改进绳索＋拉力反馈'];colors=['#3478b9','#e29232','#409877']
results={c:[json.loads((out/c/f'run{i}/summary.json').read_text(encoding='utf-8')) for i in [1,2]] for c in cases}
data={c:[np.genfromtxt(out/c/f'run{i}/trajectory.csv',delimiter=',',names=True,dtype=None,encoding='utf-8') for i in [1,2]] for c in cases}
fig,axs=plt.subplots(3,1,figsize=(11,10),sharex=True)
for c,name,color in zip(cases,names,colors):
 a=data[c][0];t=a['t'];e=np.sqrt(sum((a['p_'+k]-a['des_'+k])**2 for k in ['x','y','z']))
 axs[0].plot(t,a['p_z'],color=color,label=name);axs[1].plot(t,e*100,color=color,label=name)
 axs[2].plot(t,np.column_stack([a[f'uav{i}_thrust'] for i in [1,2,3]]).max(1),color=color,label=name)
axs[0].plot(t,a['des_z'],'k--',alpha=.5,label='目标高度');axs[0].set_ylabel('载荷高度 / m');axs[1].set_ylabel('位置误差 / cm');axs[2].set_ylabel('各机最大指令推力 / N');axs[2].axhline(4.239,color='red',ls='--',label='推力上限约4.24 N')
for ax in axs:
 for boundary in [10,20,28,34,42,48,74]:ax.axvline(boundary,color='grey',alpha=.2)
 ax.grid(alpha=.2);ax.legend(fontsize=9)
axs[-1].set_xlabel('仿真时间 / s');fig.suptitle('基础任务对照：前10秒各自对齐，之后使用相同参考');fig.tight_layout();fig.savefig(out/'基础任务对比.png',dpi=160);plt.close(fig)
fig,ax=plt.subplots(figsize=(10,5));x=np.arange(3);width=.25
for k,(c,name,color) in enumerate(zip(cases,names,colors)):
 vals=np.array([[j['phases'][phase]['rmse_m']*100 for phase in ['hover','line','circle']] for j in results[c]])
 ax.bar(x+(k-1)*width,vals.mean(0),width,label=name,color=color,alpha=.8)
 for row in vals:ax.scatter(x+(k-1)*width,row,color='black',s=14,zorder=5)
ax.set_xticks(x);ax.set_xticklabels(['悬停','直线运动','圆周运动']);ax.set_ylabel('位置均方根误差 / cm');ax.set_title('柱高为两次均值，黑点为各次结果');ax.legend();ax.grid(axis='y',alpha=.2);fig.tight_layout();fig.savefig(out/'重复实验指标.png',dpi=160);plt.close(fig)
g=np.genfromtxt(out/'地面起飞/trajectory.csv',delimiter=',',names=True,dtype=None,encoding='utf-8')
fig,axs=plt.subplots(4,1,figsize=(11,11),sharex=True)
axs[0].plot(g['t'],g['z'],label='载荷实际高度');axs[0].axhline(1,color='grey',ls='--',label='目标1 m');axs[0].set_ylabel('高度 / m')
for i in [1,2,3]:axs[1].plot(g['t'],g[f'F{i}'],label=f'无人机{i}');axs[2].plot(g['t'],g[f'T_top{i}'],label=f'绳索{i}')
axs[1].axhline(4.239,color='red',ls='--');axs[1].set_ylabel('实际施加推力 / N');axs[2].set_ylabel('绳索拉力 / N')
axs[3].plot(g['t'],g['support_payload'],label='载荷地面支撑');axs[3].plot(g['t'],sum(g[f'support_uav{i}'] for i in [1,2,3]),label='三机支撑合计');axs[3].set_ylabel('地面支撑力 / N')
for ax in axs:ax.grid(alpha=.2);ax.legend(fontsize=9)
labels={'ground':'地面','rope_tensioning':'起飞／收绳','load_lifting':'吊起载荷','formation_settling':'队形调整','airborne':'运输控制接管'}
for phase in dict.fromkeys(g['phase']):
 q=g[g['phase']==phase];axs[0].text(float(q['t'][0]),1.08,labels.get(phase,phase),fontsize=9,rotation=25)
axs[0].set_ylim(0,1.3);axs[-1].set_xlabel('仿真时间 / s');fig.suptitle('ROS地面起飞验证：支撑消失、绳索受拉与载荷离地');fig.tight_layout();fig.savefig(out/'地面起飞过程.png',dpi=160);plt.close(fig)
mech=json.loads((out/'力学与数值检查/summary.json').read_text(encoding='utf-8'));ground=json.loads((out/'地面起飞/summary.json').read_text(encoding='utf-8'));balance=json.loads((out/'仿真悬停受力检查.json').read_text(encoding='utf-8'))
rows=[]
for c,name in zip(cases,names):
 rs=results[c];row={'版本':name,'通过次数':sum(j['success'] for j in rs)}
 for phase,title in [('hover','悬停RMSE_cm'),('line','直线RMSE_cm'),('circle','圆周RMSE_cm')]:row[title]=np.mean([j['phases'][phase]['rmse_m']*100 for j in rs])
 row.update(最终误差_cm=np.mean([j['final_error_m']*100 for j in rs]),最大倾角_deg=max(j['max_tilt_deg'] for j in rs),最大推力_N=max(j['max_commanded_thrust_N'] for j in rs),最小机间距_m=min(j['min_uav_separation_m'] for j in rs));rows.append(row)
with (out/'结果汇总.csv').open('w',newline='',encoding='utf-8-sig') as f:w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
columns=list(rows[0]);table='| '+' | '.join(columns)+' |\n| '+' | '.join(['---']*len(columns))+' |\n'
for row in rows:table+='| '+' | '.join(str(row[k]) if isinstance(row[k],(str,int)) else f'{row[k]:.4f}' for k in columns)+' |\n'
md=f'''# 第一阶段模型与基础实验验证报告
日期：2026年10月22日。对象：三架无人机、三根1 m绳索、同一刚性三角载荷。

## 1. 阶段目标与完成情况
已完成模型受力检查、积分步长检查、基础悬停、直线启停、圆周运输、三版本各两次独立启动实验，以及新增地面起飞的离线与ROS验证。30项自动测试通过。这些结果建立了可重复的基础实验，不等同于鲁棒稳定性证明或实机验证。

## 2. 系统与参数
载荷质量0.278 kg，每机质量0.25 kg，重力9.81 m/s²。改进绳索线密度0.006 kg/m、EA=500 N、轴向黏性系数5 N·s，均为示例参数。每根绳索只有一个受拉弹性阻尼连接，质量各一半等效到两端；含绳总质量1.046 kg，原理想模型总质量1.028 kg。
参考轨迹→载荷位置姿态控制→期望拉力分配→各无人机推力姿态控制→力学积分→状态反馈。测力反馈沿绳索方向叠加限幅力补偿；测量来自理想仿真传感器，反馈系数0.3、最大补偿0.25 N、滤波时间常数0.05仿真秒。没有模拟真实传感器噪声、偏置或电机延迟。

## 3. 地面起飞
起始载荷中心高度0.04 m，无人机中心高度0.08 m；无人机从各吊点向外展开0.65 m，初始绳索松弛且推力为零。无人机平滑上升、收紧绳索后吊起载荷，再收拢为近似竖直绳索构型；位置和速度满足条件后交给原协同控制器。起飞控制没有直接修改坐标来达到目标高度。
ROS验证约{ground['airborne_at_s']:.2f} s后进入空中控制，末端载荷高度{ground['final_position_m'][2]:.4f} m，最大推力{max(ground['max_thrust_N']):.4f} N，最大载荷倾角{ground['max_tilt_deg']:.4f}°。
地面采用各刚体独立的中心最低高度与单向支撑约束，接触时近似平放支撑；没有完整接触多边形、摩擦、弹跳、不平地形。松绳地面形状是保持显示绳长的横向曲线，不计算分布式绳索—地面接触动力学。仅支持当前单连接绳索模型。

![地面起飞过程](地面起飞过程.png)

## 4. 力学与数值检查
静态绳索拉力分别为{mech['static_tensions_N'][0]:.6f}、{mech['static_tensions_N'][1]:.6f}、{mech['static_tensions_N'][2]:.6f} N；当前吊点坐标并非严格对称，因此拉力不完全相等。静态载荷合力残差{mech['force_balance_residual_N']:.2e} N，合力矩残差{mech['moment_balance_residual_Nm']:.2e} N·m；作用反作用检查通过，阻尼耗散率{mech['damper_dissipation_rate_W']:.4f} W。
在相同小位移扰动和固定平衡推力下，对比1、0.5、0.25 ms积分子步，持续1 s；所有存储时刻的最大位置差（1 ms与0.25 ms）为{mech['convergence']['position_difference_1ms_vs_025ms_m']:.2e} m。这是局部数值收敛检查，不能推及任意刚度、接触冲击或任意闭环任务。
六次ROS悬停末3 s的系统总推力与重量平衡最大平均残差{max(x['system_force_balance_residual_mean_N'] for x in balance):.2e} N。改进模型另外检查载荷所受绳索合力与力矩，均在0.03 N及0.001 N·m阈值内。

## 5. 统一任务与验收
每次任务82仿真秒：0—10 s对齐至1 m，10—20 s悬停，20—28 s沿x移动1 m，28—34 s保持，34—42 s返回，42—48 s保持，48—74 s半径1 m圆周一圈，74—82 s终点保持。直线位置与圆周角度均用五次平滑时间律。
本次圆周是26 s一圈的统一测试参考，不是此前官方圆周服务的10 s周期工况，两者误差不能混比。
三个版本各独立重启两次。原理想模型初始载荷高度0 m、改进模型初始1 m；前10 s分别对齐，不用于工况RMSE对比。10 s以后参考轨迹完全一致，使用原控制增益。表中全程最大倾角含对齐段，不能直接作为算法性能排名。原理想模型没有地面接触，因此三个版本对照只评价空中基础任务，地面起飞单独验证。
成功条件：最终2 s位置误差小于0.05 m、速度小于0.05 m/s；全程载荷倾角小于5°、机间距大于0.25 m、指令推力小于约4.24 N且状态有限。机间距检查不等于完成机体、绳索和载荷的全部碰撞检测。
稳定时间指位置及速度进入阈值并连续保持1 s的最早时刻。轨迹较慢，部分保持阶段一开始即满足；约0.01 s的记录值是采样分辨率量级，不代表所有运输的减摆时间。

## 6. 对照结果
下表误差为两次均值；最大倾角、最大推力取较大值；最小间距取较小值。

{table}
![基础任务对比](基础任务对比.png)

![重复实验指标](重复实验指标.png)

## 7. 结论和后续问题
六次运输均通过上述条件，地面起飞也有独立离线及ROS记录。改进模型悬停高度存在约2.7 cm偏差，当前拉力反馈后约2.9 cm。反馈已参与控制，但没有带来位置精度改善。新增等效质量与原控制器名义参数的不一致，是应进一步验证的原因，不能凭本组实验认定唯一原因。
重复实验的稳定阶段误差接近，但起始对齐阶段最大倾角存在差异，最高约2.10°，说明ROS启动及异步状态时序仍影响瞬态。已补充状态完整性门控并通过测试，不据此宣称瞬态完全一致。
当前只验证无风、理想状态测量、固定载荷参数与温和任务。未完成风扰动、传感器误差、偏心载荷、空中松绳恢复、复杂障碍物、落地及实机验证。每种版本两次重复只能用于基础可重复性检查，不支持统计完成率结论。
下一阶段先研究质量/受力补偿以及拉力环和位置环的协调，减少高度偏差；再逐项增加参数误差与扰动。

## 8. 操作与数据
日常：启动RotorTM.cmd → 起飞.cmd → 开始圆形运动.cmd；也可启动后直接执行开始圆形运动，程序会先起飞。重看完整起飞需关闭场景后重新启动，当前不提供空中瞬间重置。
本文件夹各版本run1/run2保存原始trajectory.csv及summary.json；地面起飞保存阶段、支撑力、推力和拉力。脚本在源码experiments/stage1。保留原数据及原理想模型；详细数值汇总见结果汇总.csv。
'''
(out/'第一阶段验证报告.md').write_text(md,encoding='utf-8')
parts=[];table_lines=[]
def flush():
 if not table_lines:return
 parsed=[[x.strip() for x in line.strip('|').split('|')] for line in table_lines]
 parts.append('<table><tr>'+''.join('<th>'+html.escape(x)+'</th>' for x in parsed[0])+'</tr>')
 for row in parsed[2:]:parts.append('<tr>'+''.join('<td>'+html.escape(x)+'</td>' for x in row)+'</tr>')
 parts.append('</table>');table_lines.clear()
for line in md.splitlines():
 if line.startswith('|'):table_lines.append(line);continue
 flush()
 if line.startswith('!['):parts.append('<img src="'+html.escape(line.split('](')[1][:-1])+'">')
 elif line.startswith('## '):parts.append('<h2>'+html.escape(line[3:])+'</h2>')
 elif line.startswith('# '):parts.append('<h1>'+html.escape(line[2:])+'</h1>')
 elif line.strip():parts.append('<p>'+html.escape(line)+'</p>')
flush()
page='<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>第一阶段验证报告</title><style>body{font-family:"Microsoft YaHei",sans-serif;max-width:1100px;margin:40px auto;padding:0 28px;color:#243448;line-height:1.8}h1,h2{color:#174976}table{border-collapse:collapse;font-size:13px;width:100%;margin:18px 0}th,td{border:1px solid #c7d3df;padding:8px}th{background:#eaf1f8}img{max-width:100%;height:auto}p{margin:12px 0}</style>'+''.join(parts)+'</html>'
(out/'第一阶段验证报告.html').write_text(page,encoding='utf-8')
manifest={'date':'2026-10-22','cases':results,'ground_takeoff':ground,'mechanics':mech,'baseline_parameters':{'payload_mass_kg':.278,'uav_mass_kg':.25,'length_m':1.,'rope_density_kg_per_m':.006,'EA_N':500.,'viscosity_N_s':5.,'repeats':2,'mission_duration_s':82},'source_hash_scope':'Collected after baseline experiments and final startup-state guard. Baseline physical and control laws unchanged; startup-only readiness guard added after runs.','source_sha256':{}}
for pattern in ['rotor_tm_sim/src/rotor_tm_sim/*.py','rotor_tm_control/src/rotor_tm_control/*.py','rotor_tm_sim/launch/editable_launch.launch','rotor_tm_sim/launch/rviz_config_ukf_vio.rviz','rotor_tm_config/config/rope_params/*.yaml','experiments/stage1/*.py']:
 for path in root.glob(pattern):manifest['source_sha256'][str(path.relative_to(root))]=hashlib.sha256(path.read_bytes()).hexdigest()
(out/'参数与代码版本.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False),encoding='utf-8')
a=np.genfromtxt(base/'数据/历史实验记录/改进绳索实验/trajectory.csv',delimiter=',',names=True);fig,axs=plt.subplots(2,2,figsize=(10,7));axs[0,0].plot(a['x_des'],a['y_des'],'--',label='参考');axs[0,0].plot(a['x'],a['y'],label='实际');axs[0,0].axis('equal');axs[0,0].legend();axs[0,1].plot(a['t'],np.sqrt(sum((a[k]-a[k+'_des'])**2 for k in ['x','y','z'])));axs[0,1].set_ylabel('位置误差 / m')
for i in [1,2,3]:axs[1,0].plot(a['t'],1000*a[f'max_strain_{i}'],label=f'绳索{i}');axs[1,1].plot(a['t'],a[f'top_tension_{i}_N'],label=f'绳索{i}')
axs[1,0].set_ylabel('伸长 / mm（自然长1 m）');axs[1,1].set_ylabel('拉力 / N')
for ax in axs.flat:ax.grid(alpha=.2)
fig.suptitle('与同目录最新trajectory.csv对应的结果');fig.tight_layout();fig.savefig(base/'数据/历史实验记录/改进绳索实验/verification.png',dpi=150);plt.close(fig)
print('Saved report and plots:',out)