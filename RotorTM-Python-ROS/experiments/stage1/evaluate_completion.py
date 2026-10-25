"""Evaluate ground-truth CSV under fixed criteria; incomplete/NaN runs cannot pass."""
import csv,json,sys
from pathlib import Path
import numpy as np

def duration_over_limit(t,mask):
 t=np.asarray(t,dtype=float);mask=np.asarray(mask,dtype=bool)
 return float(np.sum(np.maximum(0,np.diff(t))*mask[:-1]))
def final_hold_pass(t,error,speed):
 t=np.asarray(t);e=np.asarray(error);v=np.asarray(speed)
 return bool(len(t)>1 and t[0]<=63.05 and t[-1]>=67.9 and np.isfinite(e).all() and np.isfinite(v).all() and np.max(np.diff(t))<.2 and (e<=.05).all() and (v<=.05).all())
def evaluate(folder):
 folder=Path(folder);meta=json.loads((folder/'配置与运行状态.json').read_text(encoding='utf-8'))
 rows=list(csv.DictReader((folder/'中文原始采样.csv').open(encoding='utf-8-sig')))
 if 'airborne_stamp' not in meta:return {'工况':meta['case']['name'],'完成运输':False,'失败原因':meta.get('failure'),'任务判定':False}
 def col(name):return np.array([float(v[name]) for v in rows])
 raw_t=col('消息时间_秒');ground=raw_t<meta['airborne_stamp']
 ground_quat=np.column_stack([col('载荷真值四元数'+a) for a in 'WXYZ'])
 ground_tilt=np.degrees(np.arccos(np.clip(1-2*(ground_quat[:,1]**2+ground_quat[:,2]**2),-1,1)))
 t=col('消息时间_秒')-meta['airborne_stamp'];valid=(t>=0)&(t<=68.01);t=t[valid]
 def arr(names):return np.column_stack([col(n)[valid] for n in names])
 xyz=arr(['载荷真值'+x+'_米' for x in 'XYZ']);ref=arr(['参考'+x+'_米' for x in 'XYZ']);vel=arr(['载荷真值V'+x+'_米每秒' for x in 'XYZ'])
 quat=arr(['载荷真值四元数'+x for x in 'WXYZ']);tilt=np.degrees(np.arccos(np.clip(1-2*(quat[:,1]**2+quat[:,2]**2),-1,1)))
 force=arr(['推力%d_牛'%i for i in range(1,4)]);tension=arr(['绳端拉力%d_牛'%i for i in range(1,7)]);strain=arr(['应变%d'%i for i in range(1,4)]);slack=arr(['松弛段%d'%i for i in range(1,4)])
 err=np.linalg.norm(xyz-ref,axis=1);speed=np.linalg.norm(vel,axis=1);finite=all(np.isfinite(x).all() for x in [t,xyz,ref,vel,quat,force,tension,strain,slack]);limits=np.array(meta['snapshots']['/sim/takeoff_nominal_parameters']['max_thrust_N'])
 sep=[];uavs=[]
 for i in range(1,4):uavs.append(arr(['无人机%d真值'%i+x+'_米' for x in 'XYZ']))
 for i,j in [(0,1),(0,2),(1,2)]:sep.append(np.linalg.norm(uavs[i]-uavs[j],axis=1))
 sep=np.min(np.array(sep),axis=0);finite=finite and np.isfinite(sep).all()
 circle=(t>=30)&(t<58);final=t>=63;early=t<=3;hover=(t>=25)&(t<30)
 sat=np.any(force>=.98*limits,axis=1);near_slack=np.any(tension<=.01,axis=1)
 result={'工况':meta['case']['name'],'完成运输':bool(meta['status']=='completed' and t[-1]>=67.9),'有效全空中数据':bool(finite),'失败原因':meta.get('failure'),'空中采样数':len(t),'空中持续时间_秒':float(t[-1]),'全空中最大位置误差_米':float(np.max(err)),'交接后3秒最大位置误差_米':float(np.max(err[early])),'圆周位置RMSE_米':float(np.sqrt(np.mean(err[circle]**2))) if circle.any() else None,'末5秒最大位置误差_米':float(np.max(err[final])) if final.any() else None,'末5秒最大速度_米每秒':float(np.max(speed[final])) if final.any() else None,'终点误差_米':float(err[-1]),'载荷最大倾角_度':float(np.max(tilt)),'载荷倾角超过1度持续_秒':duration_over_limit(t,tilt>1),'载荷倾角超过5度持续_秒':duration_over_limit(t,tilt>5),'位置超过005米持续_秒':duration_over_limit(t,err>.05),'位置超过015米持续_秒':duration_over_limit(t,err>.15),'三机各自最大推力_牛':np.max(force,axis=0).tolist(),'最小推力余量_牛':float(np.min(limits-force)),'推力接近上限持续_秒':duration_over_limit(t,sat),'最小空中绳端拉力_牛':float(np.min(tension)),'最大空中绳端拉力_牛':float(np.max(tension)),'接近松绳持续_秒':duration_over_limit(t,near_slack),'最大轴向应变':float(np.max(strain)),'最小机间中心距_米':float(np.min(sep)),'机间距小于03米持续_秒':duration_over_limit(t,sep<.3),'末5秒稳定保持通过':final_hold_pass(t[final],err[final],speed[final]),'绳索强度安全':'未判定：没有标定断裂或允许工作拉力','碰撞安全':'只检查无人机中心距，未覆盖机体/绳索/载荷全几何碰撞'}
 result['首条记录至空中交接_秒']=float(meta['airborne_stamp']-raw_t[0])
 result['起飞过程最大载荷倾角_度']=float(np.max(ground_tilt[ground])) if ground.any() else None
 result['配置测量时延_秒']=meta['sensors']['delay_s']
 age=col('消息时间_秒')[valid]-col('载荷测量时间_秒')[valid]
 result['实际收到载荷测量年龄中位_秒']=float(np.nanmedian(age[t>=.1])) if np.any(t>=.1) else None
 result['最大采样间隔_秒']=float(np.max(np.diff(t))) if len(t)>1 else None
 result['记录最大实际外力X_牛']=float(np.max(col('外力X_牛')[valid]))
 result['预定外力窗口已到达']=bool(t[-1]>=43) if meta['case'].get('external') else None
 # Cable angle is computed from actual UAV positions and rotated actual anchors, never from desired paths.
 rho=np.array(meta['snapshots']['/sim/physical_parameters']['anchors_m']);w=quat[:,0];v=quat[:,1:]
 angles=[]
 for i,u in enumerate(uavs):
  a=np.broadcast_to(rho[i],v.shape);rotated=a+2*np.cross(v,np.cross(v,a)+w[:,None]*a);delta=u-(xyz+rotated)
  angle=np.degrees(np.arccos(np.clip(delta[:,2]/np.maximum(np.linalg.norm(delta,axis=1),1e-12),-1,1)));angles.append(angle)
 result['各绳最大偏离铅直角_度']=[float(a.max()) for a in angles]
 if t[-1]>=58:
  path=xyz[t>=30];theta=np.unwrap(np.arctan2(path[:,1],path[:,0]+1.))
  result['实测载荷绕固定参考圆心圈数']=float((theta[-1]-theta[0])/(2*np.pi))
 else:result['实测载荷绕固定参考圆心圈数']=None
 result['终点各绳角度标准差_度']=[float(a[final].std()) if final.any() else None for a in angles]
 result['任务判定']=bool(result['完成运输'] and finite and result['末5秒稳定保持通过'] and np.max(err)<=.15 and np.max(tilt)<=5 and np.min(tension)>.01 and np.min(limits-force)>=-1e-6 and np.min(sep)>=.3 and result['最大采样间隔_秒']<.2)
 result['更严格全程005米通过']=bool(result['任务判定'] and np.max(err)<=.05)
 (folder/'统一评价.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8');return result
if __name__=='__main__':
 folder=Path(sys.argv[1]);results=[]
 cases=json.loads((folder/'实验清单.json').read_text(encoding='utf-8'))
 for manifest in ['分离实验清单.json','追加实验清单.json']:
  if (folder/manifest).exists():cases+=json.loads((folder/manifest).read_text(encoding='utf-8'))
 for case in cases:
  p=folder/case['name']
  if (p/'配置与运行状态.json').exists():results.append(evaluate(p))
 (folder/'统一评价汇总.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
 print(json.dumps(results,ensure_ascii=False,indent=2))
