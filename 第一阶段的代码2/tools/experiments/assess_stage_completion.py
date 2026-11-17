"""Common recorded-data stage acceptance and paired statistics; never edit samples."""
import sys,json,csv
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import t as student
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());sys.path.insert(0,str(R));import project_paths
from core_charts import columns
from transport_acceptance import assess
from simple_results import publish_safely
G=R.parent/'数据/05_其他实验/阶段补齐_20261114';D=R.parent/'报告/阶段任务落实_20261114'

def native_columns(path):
 with Path(path).open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
 def value(v):return 1. if v=='True' else 0. if v=='False' else float(v)
 return {k:np.array([value(v[k]) for v in rows]) for k in rows[0]} if rows else {}

def evaluate(folder):
 result=json.loads((folder/'结果摘要.json').read_text(encoding='utf-8'));cfg=json.loads((folder/'初始参数与来源.json').read_text(encoding='utf-8'));c=columns(folder/'中文采样数据.csv');terminal=assess(folder,render=False,publish=False)
 if not c or not len(c['任务时间_秒']):return {'通过':False,'原因':'无有效任务记录','终点验收':terminal}
 n=cfg['真实参数组']['构型']['n'];t=c['任务时间_秒'];actual=np.column_stack([c['载荷实际'+a+'_米'] for a in 'XYZ']);rot=Rotation.from_quat(np.column_stack([c['载荷四元数'+a+'_无量纲'] for a in ['qx','qy','qz','qw']])).as_matrix();rho=np.array(cfg['实际生效参数']['真实生效参数']['吊点相对质心_米']);vehicles=[np.column_stack([c[f'无人机{i}位置{a}_米'] for a in 'XYZ']) for i in range(1,n+1)]
 distances=[np.linalg.norm(vehicles[i]-vehicles[j],axis=1) for i in range(n) for j in range(i)];radius=cfg['真实参数组']['几何']['无人机保守球半径_米'];minimum=float(min(a.min() for a in distances));diag=columns(folder/'控制误差诊断.csv')
 peakdirection=max(float(abs(diag[f'无人机{i}绳向误差_度']).max()) for i in range(1,n+1)) if diag else float('inf')
 # Same-state actual force direction, sampled at native-state cadence.
 native=native_columns(folder/'原生物理状态.csv');force=columns(folder/'挂点测力反馈.csv');positive=[]
 for k,tn in enumerate(native['任务时间_秒']):
  if tn<0:continue
  j=int(np.argmin(abs(force['物理时间_秒']-(tn+2.))))
  if abs(force['物理时间_秒'][j]-(tn+2.))>.006:continue
  x=np.array([native[f'原版状态向量第{i}项'][k] for i in range(13*(n+1))]);q=x[6:10];A=Rotation.from_quat(q[[1,2,3,0]]).as_matrix()
  for i in range(n):
   direction=x[13*(i+1):13*(i+1)+3]-(x[:3]+A@rho[i]);direction/=np.linalg.norm(direction);f=np.array([force[f'吊点{i+1}仿真真值受力{a}_牛'][j] for a in 'XYZ']);positive.append(float(direction@f))
 mintension=min(positive) if positive else None
 checks={'记录及终点保持':terminal['终点条件通过'],'最大位置误差不超0.5米':result.get('最大位置误差_米',float('inf'))<=.5,'载荷倾角不超45度':result.get('载荷倾角峰值_度',float('inf'))<=45,'机体保守包络分离':minimum>2*radius,'实际正拉力':mintension is not None and mintension>.5,'绳向误差不超10度':peakdirection<=10,'无总推力裁剪':result.get('总推力裁剪次数',1)==0,'上游源码未改':result.get('上游源码未改变',False)}
 allocation=columns(folder/'分配可行性.csv') if (folder/'分配可行性.csv').exists() else None
 if allocation:checks['虚拟分配不等式满足']=float(allocation['最大不等式越界'].max())<1e-5
 record={'通过':bool(all(checks.values())),'各项':{k:bool(v) for k,v in checks.items()},'终点验收':terminal,'最小实际拉力_牛':mintension,'最小机间距离_米':minimum,'绳向误差峰值_度':peakdirection,'边界':'采样级代表性验收，非完整桨气动/连续碰撞或真实飞行认证'}
 (folder/'阶段统一验收.json').write_text(json.dumps(record,ensure_ascii=False,indent=2),encoding='utf-8');return record

def main():
 records=[]
 for parent in sorted(G.iterdir()):
  if not parent.is_dir():continue
  if '--foundation-only' in sys.argv and parent.name.startswith('配对种子'):continue
  finished=sorted(parent.glob('第*/结果摘要.json'))
  if not finished:continue
  f=finished[-1];folder=f.parent
  if not (folder/'初始参数与来源.json').exists():continue
  try:
   value=evaluate(folder);result=json.loads(f.read_text(encoding='utf-8'));records.append({'实验':parent.name,'目录':str(folder),'结果':result,'验收':value});print(parent.name,value['通过'],flush=True)
  except Exception as exc:records.append({'实验':parent.name,'目录':str(folder),'验收':{'通过':False,'核查异常':repr(exc)}});print(parent.name,repr(exc),flush=True)
 (D/('基础统一验收汇总.json' if '--foundation-only' in sys.argv else '阶段统一验收汇总.json')).write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')
 pairs=[]
 for seed in range(30):
  a=next((v for v in records if v['实验']==f'配对种子{seed:02d}_spread_integral'),None);b=next((v for v in records if v['实验']==f'配对种子{seed:02d}_spread_constrained'),None)
  if a and b:
   complete=bool(a['验收'].get('终点验收',{}).get('记录覆盖完整任务') and b['验收'].get('终点验收',{}).get('记录覆盖完整任务'))
   pairs.append({'种子':seed,'两者完整':complete,'基线通过':a['验收']['通过'],'候选通过':b['验收']['通过'],'RMSE配对差_米':b['结果']['位置RMSE_米']-a['结果']['位置RMSE_米'] if complete else None})
 delta=np.array([v['RMSE配对差_米'] for v in pairs if v['两者完整']]);mean=float(delta.mean()) if len(delta) else None;ci=None
 if len(delta)>1:
  margin=float(student.ppf(.975,len(delta)-1)*delta.std(ddof=1)/np.sqrt(len(delta)));ci=[mean-margin,mean+margin]
 stats={'预定配对数':30,'已有配对数':len(pairs),'完整配对数':len(delta),'基线统一验收成功数':sum(v['基线通过'] for v in pairs),'候选统一验收成功数':sum(v['候选通过'] for v in pairs),'配对RMSE均差_米_候选减基线':mean,'均差95%t区间_米':ci,'边界':'固定基础往返、状态噪声/40ms时延/初始速度的验证集；不包含执行器滞后或山地路线；未完整运行不参与RMSE均差，仍计失败。无显著差异不能称候选更优。','各配对':pairs}
 if '--foundation-only' not in sys.argv:(D/'三十种子配对统计.json').write_text(json.dumps(stats,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps({k:v for k,v in stats.items() if k!='各配对'},ensure_ascii=False),flush=True)
if __name__=='__main__':main()
