"""Common acceptance including angular rates, rotor limits and sway decay."""
from pathlib import Path
import sys,json,csv
import numpy as np
from scipy.spatial.transform import Rotation

def evaluate(p):
 meta=json.loads((p/'配置与初态.json').read_text(encoding='utf-8'));rows=list(csv.DictReader((p/'中文原始数据.csv').open(encoding='utf-8-sig')));d={k:np.array([float(x[k]) for x in rows]) for k in rows[0]};t=d['仿真时间_秒'];n=len(meta['rho_m']);final=t>=19;early=(t>=10)&(t<15)
 arr=lambda names:np.column_stack([d[x] for x in names]);pos=arr(['载荷'+x+'_米' for x in 'XYZ']);ref=arr(['参考位置'+x+'_米' for x in 'XYZ']);error=np.linalg.norm(pos-ref,axis=1);speed=np.linalg.norm(arr(['载荷V'+x+'_米每秒' for x in 'XYZ']),axis=1);omega=np.linalg.norm(arr(['载荷角速度'+x+'_弧度每秒' for x in 'XYZ']),axis=1);q=arr(['载荷四元数'+x for x in 'XYZW']);angle=np.degrees(Rotation.from_quat(q).magnitude())
 rope=arr(['绳方向角速度%d_每秒'%i for i in range(1,n+1)]);T=arr(['实际拉力%d_牛'%i for i in range(1,n+1)]);rotor=arr(['旋翼%d_%d_牛'%(i,j) for i in range(1,n+1) for j in range(1,5)])
 uavomega=np.column_stack([np.linalg.norm(arr(['无人机%d角速度'%i+x+'_弧度每秒' for x in 'XYZ']),axis=1) for i in range(1,n+1)])
 rms=lambda v,k:float(np.sqrt(np.mean(np.square(v[k])))) if k.any() else None
 description=p.name.replace('mass_scale','载荷质量倍率').replace('length_scale','绳长倍率').replace('anchor_scale','吊点尺寸倍率')
 result={'工况':p.name,'工况中文说明':description,'完成':bool(meta['failure'] is None and t[-1]>=23.99),'末5秒最大位置误差_米':float(error[final].max()) if final.any() else None,'末5秒最大速度_米每秒':float(speed[final].max()) if final.any() else None,'末5秒最大载荷姿态角_度':float(angle[final].max()) if final.any() else None,'末5秒最大载荷角速度_弧度每秒':float(omega[final].max()) if final.any() else None,'末5秒最大机体角速度_弧度每秒':float(uavomega[final].max()) if final.any() else None,'末5秒最大绳方向角速度_每秒':float(rope[final].max()) if final.any() else None,'前窗口绳摆RMS_每秒':rms(rope,early),'末窗口绳摆RMS_每秒':rms(rope,final),'最小拉力_牛':float(T.min()),'旋翼最小力_牛':float(rotor.min()),'旋翼最大力_牛':float(rotor.max()),'旋翼力上限_牛':meta['bounded_actuator']['per_rotor_max_N'],'最大控制执行推力差_牛':max(float(np.max(np.abs(d['指令推力%d_牛'%i]-d['实际推力%d_牛'%i]))) for i in range(1,n+1)),'最大控制执行力矩差_牛米':max(float(np.max(np.abs(d['指令力矩%d%s_牛米'%(i,x)]-d['实际力矩%d%s_牛米'%(i,x)]))) for i in range(1,n+1) for x in 'XYZ')}
 seps=[np.linalg.norm(arr(['无人机%d'%i+x+'_米' for x in 'XYZ'])-arr(['无人机%d'%j+x+'_米' for x in 'XYZ']),axis=1) for i in range(1,n+1) for j in range(i+1,n+1)]
 result['最小机间距_米']=min(float(x.min()) for x in seps)
 finite=all(np.isfinite(x).all() for x in d.values());result['绳摆不持续放大']=result['末窗口绳摆RMS_每秒'] is not None and result['末窗口绳摆RMS_每秒']<=max(result['前窗口绳摆RMS_每秒'] or 0,1e-4)
 limits={'末5秒最大位置误差_米':.02,'末5秒最大速度_米每秒':.02,'末5秒最大载荷姿态角_度':1.,'末5秒最大载荷角速度_弧度每秒':.02,'末5秒最大机体角速度_弧度每秒':.05,'末5秒最大绳方向角速度_每秒':.03}
 failed=[k for k,v in limits.items() if result[k] is None or result[k]>=v]
 if not result['完成']:failed.append('完整运行')
 if not finite:failed.append('有限数值')
 if not result['绳摆不持续放大']:failed.append('绳摆衰减')
 if T.min()<=0:failed.append('张紧')
 if rotor.min()<-1e-10 or rotor.max()>meta['bounded_actuator']['per_rotor_max_N']+1e-10:failed.append('旋翼约束')
 if result['最小机间距_米']<.3:failed.append('间距')
 result['未通过项']=failed;result['通过']=not failed
 (p/'统一评价.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8');return result
if __name__=='__main__':
 folder=Path(sys.argv[1]);results=[]
 for p in sorted(folder.iterdir()):
  if p.is_dir() and (p/'配置与初态.json').exists():results.append(evaluate(p))
 (folder/'恢复与参数验收汇总.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
 for r in results:print(r['工况'],r['通过'],r['未通过项'])
