from pathlib import Path
import json,hashlib,html
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root=Path(r'C:\Users\lenovo\Desktop\空中合力');out=root/'数据/第一阶段真实性核查';repo=root/'第一阶段的代码/RotorTM-Python-ROS'
cases=['slow_nominal','fast_nominal','fast_nominal_h05','zero_thrust','limited_thrust','mass_mismatch','external_pulse']
summaries={c:json.loads((out/c/'summary.json').read_text(encoding='utf-8')) for c in cases}
fig,axes=plt.subplots(3,1,figsize=(10,9),sharex=True)
for c,label in [('slow_nominal','Previous takeoff'),('fast_nominal','Revised takeoff')]:
 a=np.genfromtxt(out/c/'trajectory.csv',delimiter=',',names=True)
 axes[0].plot(a['sim_t'],a['payload_z'],label=label)
 axes[1].plot(a['sim_t'],np.maximum.reduce([a['F1'],a['F2'],a['F3']]),label=label)
 axes[2].plot(a['sim_t'],np.maximum.reduce([a['T1'],a['T2'],a['T3']]),label=label)
for ax,y in zip(axes,['Actual payload height (m)','Peak UAV thrust (N)','Peak cable tension (N)']):ax.set_ylabel(y);ax.grid(alpha=.3);ax.legend()
axes[-1].set_xlabel('Simulation time (s)');fig.tight_layout();fig.savefig(out/'起飞原始数据对比.png',dpi=150);plt.close(fig)
fig,axes=plt.subplots(2,1,figsize=(10,6),sharex=True)
for c in ['fast_nominal','zero_thrust','limited_thrust','mass_mismatch','external_pulse']:
 a=np.genfromtxt(out/c/'trajectory.csv',delimiter=',',names=True)
 axes[0].plot(a['sim_t'],a['payload_z'],label=c)
 axes[1].plot(a['sim_t'],np.hypot(a['payload_x'],a['payload_y']),label=c)
axes[0].set_ylabel('Actual height (m)');axes[1].set_ylabel('Horizontal displacement (m)');axes[1].set_xlabel('Simulation time (s)')
for ax in axes:ax.grid(alpha=.3);ax.legend(fontsize=8)
fig.tight_layout();fig.savefig(out/'反例与扰动原始数据.png',dpi=150);plt.close(fig)
rows=[]
for c,s in summaries.items():
 rows.append(f"| {c} | {s['qualified_takeoff_at_sim_s']} | {s['load_liftoff_at_sim_s']} | {max(s['max_thrust_N']):.4f} | {s['max_payload_horizontal_displacement_m']:.5f} |")
live='ROS 实际窗口验证正在进行，不能预先填写结果。'
f=out/'ROS起飞/summary.json'
if f.exists():
 s=json.loads(f.read_text(encoding='utf-8'));live=f"ROS 起飞：仿真用时 {s['takeoff_simulation_s']:.2f} s；实际等待 {s['takeoff_wall_s']:.2f} s；最大推力 {max(s['max_thrust_N']):.4f} N；最终位置 {s['final_position_m']}。"
f=out/'ROS圆周/summary.json'
if f.exists():
 s=json.loads(f.read_text(encoding='utf-8'));live+=f"\n\nROS 圆周：位置 RMSE {s['position_rmse_m']:.5f} m，最大误差 {s['max_position_error_m']:.5f} m，最大载荷倾角 {s['max_tilt_deg']:.5f}°。"
text='''# 第一阶段真实性核查与起飞改进报告

本报告记录数值仿真，不是实测飞行数据，也不等同于复现论文全部结果。每个算例目录提供原始 trajectory.csv、summary.json 和日志；下表按保存数据读取，没有预设成功数值。

## 一、修改及原因

旧起飞参考用 20 秒上升、8 秒队形收缩，且至少 30 秒才可交接。新方案依次自由上升、低速收紧、载荷提升、恒绳端跨度队形收缩；阶段时长由速度和加速度约束计算。收缩路径避免旧直线收缩造成的绳端距离缩短与载荷下沉。只有实际位置、速度、倾角、无人机速度、张紧和推力条件持续满足 0.6 秒才交接。轨迹是输入，实际状态由力和力矩数值积分得到；控制器逐步检查不改写状态。

## 二、数值结果

None 表示在该算例的运行时段内未发生，不能改记为成功。无推力与 1 N 限推力算例各运行 5 秒，其他算例运行时间见原始记录。

| 工况 | 满足持续起飞条件 / 仿真秒 | 载荷离地 / 仿真秒 | 最大单机推力 / N | 最大水平偏移 / m |
|---|---:|---:|---:|---:|
'''+ '\n'.join(rows)+'''

![起飞对比](起飞原始数据对比.png)

![反例检查](反例与扰动原始数据.png)

质量失配算例在控制器构造后增加被控载荷本体质量 20%，控制器仍使用原标称质量；外力算例对载荷施加 0.2 N 水平力，持续 0.4 秒。这些有限算例用于暴露模型问题，不构成广泛鲁棒性证明。

## 三、独立力学核查

从各刚体原始速度与质量重建总动量，用中心差分与实际推力、重力和外加力比较，不复用内部绳索拉力。名义工况最大残差 0.004655 N，质量失配工况最大 0.004903 N；0.02 N 检查阈值通过。残差包含采样差分误差，不应宣称严格等于零。

关闭地面支撑与推力的自由落体算例运行 0.2 秒，系统质心下降约 0.1962 m，与重力公式一致。积分子步从 0.001 秒减半至 0.0005 秒，起飞载荷位置最大差异约 0.0000233 m。详见独立动力学核查.json。这些检查支持代码内部一致性，不证明真实材料、真实飞机与模型一致。

## 四、ROS 实际运行

'''+live+'''

ROS 各话题异步接收：起飞记录首行地面支撑值为订阅初始化占位零，并非实际零支撑；原始 CSV 保留，summary.json 已标注无效。该项不能用于证明地面支撑力。

仿真秒与墙钟秒必须分开：电脑算得慢会增加实际等待时间，不能通过修改时间戳伪装成更快起飞。缓存 ROS 参数读取减少通信开销，不改变物理积分步长。

## 五、绳索和传感器的真实适用范围

当前每根绳索是一个只受拉的弹性阻尼连接，绳质量等效分到端点。张紧时拉力由伸长与轴向相对速度计算；松弛时不传递压力。它没有内部绳节点，不能计算松绳下垂形状、甩绳、绳地摩擦及绳间接触。此前绘制的下垂曲线只是示意，已从默认显示中移除；灰色虚线表示端点连接且形状未知，绝不能把它称为真实绳形。

绳索线密度 0.006 kg/m、轴向刚度参数 500 N、黏性参数 5 N·s 是示例输入，尚未通过实际绳索拉伸试验标定。地面采用理想平面和最低中心高度支撑，接触时约束高度及姿态，不含摩擦、起落架变形、接触多边形或倾覆。起飞近地过程只能在这些假设下解释。

拉力反馈已参与控制，但来自仿真模型的理想拉力读数；位置、速度也是理想状态。真实挂点传感器存在噪声、偏置、延迟与安装方向误差，多轴传感器才可直接获得完整受力方向。挂点瞬时拉力不等于静态载荷重量；运输加速度和绳重等影响必须纳入估计。

## 六、第一阶段完成情况与未完成项

- 已有证据：三机刚性载荷与单向弹性绳索基础模型；静力、自由落体、动量和积分步长检查；理想拉力反馈；地面起飞流程；历史悬停、直线、圆周及重复实验；本次零推力、限推力、质量失配和外力反例。历史实验保持原样，不能视作本次代码的全部重新验证。
- 本轮完整运行结果以第四节及 ROS 原始数据为准。没有找到原开题报告 Word 原件，因此不能声称逐条对照了原文验收要求。
- 尚未完成：实物参数标定、真实松绳和接触动力学、传感器噪声与延迟验证、实际飞控和硬件验证。当前不把这些项目标为完成，也不宣称完整真实绳索已验证。
- 可进入后续控制研究的范围：明确上述假设的基础仿真平台。应先保存本轮基线，再逐项增加质心偏移、风扰动和测量误差；每次只改一类因素并记录失败案例。若第一阶段要求对应实物或完整真实绳索，仍需上述标定和模型工作。

## 七、复现与数据来源

正常使用保持原入口：启动RotorTM.cmd → 起飞.cmd → 开始圆形运动.cmd。ROS 本轮测试保持场景运行；若当前已经悬停，不要重复触发起飞。重新从地面开始需关闭场景后重新启动。

数值审计入口：RotorTM-Python-ROS/experiments/stage1/run_takeoff_audits.py、audit_independent_physics.py；实际 ROS 测试入口 run_live_audit.sh，要求新鲜地面场景。配置位于 rotor_tm_config/config/rope_params/hybrid_cables.yaml。文件指纹见文件指纹.json，用于区分后续修改，不应混用不同版本结果。
'''
(out/'核查报告.md').write_text(text,encoding='utf-8')
# HTML keeps source text and embeds actual plots, no dependency on external services.
body=html.escape(text)
for name in ['起飞原始数据对比.png','反例与扰动原始数据.png']:
 marker='![起飞对比]('+name+')' if name.startswith('起飞') else '![反例检查]('+name+')'
 body=body.replace(html.escape(marker),f'</pre><img src="{name}" style="max-width:100%"><pre>')
(out/'核查报告.html').write_text('<meta charset="utf-8"><title>第一阶段真实性核查</title><style>body{max-width:1080px;margin:36px auto;font:16px/1.8 sans-serif;padding:20px}pre{white-space:pre-wrap;font:inherit}</style><pre>'+body+'</pre>',encoding='utf-8')
manifest={str(f.relative_to(repo)):hashlib.sha256(f.read_bytes()).hexdigest() for f in repo.rglob('*.py') if f.name in ['ground_takeoff.py','flexible_cables.py','flexible_simulation.py','cable_geometry.py','controller_node.py']}
manifest['rope_config']=hashlib.sha256((repo/'rotor_tm_config/config/rope_params/hybrid_cables.yaml').read_bytes()).hexdigest()
(out/'文件指纹.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
print(live)