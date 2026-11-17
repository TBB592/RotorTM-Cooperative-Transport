import sys,json,csv,hashlib
from pathlib import Path
import numpy as np
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());sys.path.insert(0,str(R));import project_paths
from transport_acceptance import assess
from simple_results import publish_safely
from core_charts import columns
from scipy.spatial.transform import Rotation
G=R.parent/'数据/05_其他实验/开题对照_随机圆柱_物理外力校正_20261114';D=R.parent/'报告/开题对照与自查_20261114/修正外力接口批次';D.mkdir(exist_ok=True)
records=[]
for f in sorted(G.rglob('结果摘要.json')):
 folder=f.parent;result=json.loads(f.read_text(encoding='utf-8'));cfg=json.loads((folder/'初始参数与来源.json').read_text(encoding='utf-8'));c=columns(folder/'中文采样数据.csv')
 if not c or len(c['任务时间_秒'])<2:
  records.append({'目录':str(folder),'结果':result,'验收':{'通过':False,'原因':'记录不足/初始化失败'}});continue
 terminal=assess(folder);t=c['任务时间_秒'];load=np.column_stack([c['载荷实际'+a+'_米'] for a in 'XYZ']);rot=Rotation.from_quat(np.column_stack([c['载荷四元数'+a+'_无量纲'] for a in ['qx','qy','qz','qw']])).as_matrix()
 mech=cfg['真实配置文件快照']['mechanism.yaml'];rho=np.array([[p[a] for a in 'xyz'] for p in mech['rho']]);vehicles=[np.column_stack([c['无人机%d位置%s_米'%(i,a)] for a in 'XYZ']) for i in range(1,4)];angles=[];distances=[];uav_tilt=[]
 for i,p in enumerate(vehicles,1):
  v=p-(load+np.einsum('nij,j->ni',rot,rho[i-1]));angles.append(np.degrees(np.arccos(np.clip(v[:,2]/np.linalg.norm(v,axis=1),-1,1))))
  w=np.column_stack([c['无人机%d四元数%s_无量纲'%(i,a)] for a in ['qw','qx','qy','qz']]);w/=np.linalg.norm(w,axis=1)[:,None];uav_tilt.append(np.degrees(np.arccos(np.clip(1-2*(w[:,1]**2+w[:,2]**2),-1,1))))
 for i in range(3):
  for j in range(i):distances.append(np.linalg.norm(vehicles[i]-vehicles[j],axis=1))
 diag=columns(folder/'控制误差诊断.csv');direction_peak=max(float(abs(diag['无人机%d绳向误差_度'%i]).max()) for i in range(1,4))
 direction_end=max(float(abs(diag['无人机%d绳向误差_度'%i][diag['任务时间_秒']>=t[-1]-3]).max()) for i in range(1,4))
 radius=cfg['真实参数组']['几何']['无人机保守球半径_米'];env=columns(folder/'廊道扰动与几何检查.csv')
 checks={'终点连续保持':terminal['终点条件通过'],'位置采样峰值不超0.5米':result['最大位置误差_米']<=.5,'载荷倾角不超45度':result['载荷倾角峰值_度']<=45,'无人机倾角不超30度':max(a.max() for a in uav_tilt)<=30,'机间保守包络不相交':min(a.min() for a in distances)>2*radius,'绳向跟踪峰值不超10度':direction_peak<=10,'末3秒绳向跟踪不超3度':direction_end<=3,'无推力裁剪':result['总推力裁剪次数']==0,'无环境/姿态停止记录':float(env['保守碰撞数'].max())==0,'原模型文件未改':result['上游源码未改变']}
 safety={'通过':bool(all(checks.values())),'各项':{k:bool(v) for k,v in checks.items()},'终点验收':terminal,'有效绳长_米':mech['cable_length'],'各绳张开角范围_度':[[float(a.min()),float(a.max())] for a in angles],'最小机间中心距离_米':float(min(a.min() for a in distances)),'最大无人机倾角_度':float(max(a.max() for a in uav_tilt)),'绳向误差峰值_度':direction_peak,'末3秒最大绳向误差_度':direction_end,'边界':'采样级代表性仿真验收，非普适/真机/连续时间安全证明。张开角非零不作为失败，误差比较控制器当次期望绳向。'}
 (folder/'安全与稳定验收.json').write_text(json.dumps(safety,ensure_ascii=False,indent=2),encoding='utf-8');records.append({'目录':str(folder),'结果':result,'任务':cfg['任务'],'验收':safety});publish_safely(folder)
(D/'全部候选实测与验收.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps([{'目录':r['目录'],'通过':r['验收']['通过'],'速度':r['结果'].get('实际速度峰值_米每秒'),'未通过项':[k for k,v in r['验收'].get('各项',{}).items() if not v]} for r in records],ensure_ascii=False,indent=2))
