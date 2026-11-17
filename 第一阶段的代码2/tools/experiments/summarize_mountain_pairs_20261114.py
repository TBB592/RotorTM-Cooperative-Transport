"""Summarize saved evidence; missing/failed cases remain explicit."""
import sys,json,csv
from pathlib import Path
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());sys.path.insert(0,str(R));import project_paths
import numpy as np
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams['font.sans-serif']=['Microsoft YaHei','SimHei','DejaVu Sans'];plt.rcParams['axes.unicode_minus']=False
G=R.parent/'数据/05_其他实验/山地配对验证_20261114';D=R.parent/'报告/验证推进_20261114'
rows=[]
for p in sorted(G.rglob('结果摘要.json')):
 v=json.loads(p.read_text(encoding='utf-8'));accept=p.parent/'安全与稳定验收.json';a=json.loads(accept.read_text(encoding='utf-8')) if accept.exists() else {}
 rows.append({'工况':p.parent.parent.name,'通过':a.get('通过','尚未验收'),'RMSE_厘米':100*v.get('位置RMSE_米',float('nan')),'峰值误差_厘米':100*v.get('最大位置误差_米',float('nan')),'终点误差_毫米':1000*v.get('末段位置误差_米',float('nan')),'峰值速度_米每秒':v.get('实际速度峰值_米每秒'),'裁剪次数':v.get('总推力裁剪次数'),'异常':v.get('异常'),'原始目录':str(p.parent)})
if rows:
 with (D/'配对结果表.csv').open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
labels=['理想','增重15%','噪声时延0','噪声时延1'];conds=['ideal_seed0','mass_bias_seed0','local_imu_delay_seed0','local_imu_delay_seed1']
fig,axes=plt.subplots(1,2,figsize=(12,5));x=np.arange(4)
for j,(key,ylabel) in enumerate([('RMSE_厘米','位置RMSE（厘米）'),('终点误差_毫米','末次采样位置误差（毫米）')]):
 for k,(name,display) in enumerate([('spread_geometric','几何＋张开'),('spread_integral','积分方案')]):
  vals=[next((v[key] for v in rows if v['工况']==name+'_'+c),np.nan) for c in conds]
  axes[j].bar(x+(k-.5)*.34,vals,.34,label=display)
 axes[j].set_xticks(x);axes[j].set_xticklabels(labels);axes[j].set_ylabel(ylabel);axes[j].grid(axis='y',alpha=.2);axes[j].legend()
fig.suptitle('同模型同路线配对；噪声工况包含滤波差异');fig.tight_layout();fig.savefig(D/'配对指标对比.png',dpi=150);plt.close(fig)
text='# 本轮配对实验结果\n\n图左比较全程三维位置RMSE，图右比较最后一次记录的位置误差；终点误差小不单独代表终点稳定或安全。完整验收另查每次安全与稳定验收.json。\n\n'
text+='| 工况 | 通过 | RMSE/cm | 终点/mm | 峰值m/s |\n|---|---|---:|---:|---:|\n'
for v in rows:text+='| %s | %s | %.3f | %.3f | %s |\n'%(v['工况'],v['通过'],v['RMSE_厘米'],v['终点误差_毫米'],v['峰值速度_米每秒'])
text+='\n理想/增重工况是积分开关对照；噪声时延还包含滤波开关差异，不能单独归因于积分。只测试有限工况和两随机种子，不证明广泛适用性或真机可靠性。未修改默认算法和物理模型，失败不删除。\n'
(D/'配对实验结果.md').write_text(text,encoding='utf-8');print(json.dumps(rows,ensure_ascii=False,indent=2))
