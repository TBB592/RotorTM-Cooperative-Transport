"""Run the tasks in chapter 3 of the supplied research proposal, from physics."""
from pathlib import Path
import sys,os,json,csv,hashlib,subprocess,time
import numpy as np
from scipy.spatial.transform import Rotation
from proposal_phase1_core import *
from bounded_actuator import TeamWrenchActuator
FIELDS=['X_米','Y_米','Z_米','VX_米每秒','VY_米每秒','VZ_米每秒','四元数W','四元数X','四元数Y','四元数Z','角速度X_弧度每秒','角速度Y_弧度每秒','角速度Z_弧度每秒']
def save(folder,header,rows,summary,config):
 folder.mkdir(parents=True,exist_ok=True)
 with (folder/'中文原始数据.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.writer(f);w.writerow(header);w.writerows(rows)
 for name,obj in [('结果摘要.json',summary),('参数与接口.json',config)]: (folder/name).write_text(json.dumps(obj,ensure_ascii=False,indent=2),encoding='utf-8')
def free_case(out,label):
 _,_,u,_=configurations();u=u[0];u.mass=yaml.safe_load((ROOT/'rotor_tm_config/config/uav_params/snapdragonfly.yaml').read_text(encoding='utf-8'))['mass']
 m=RigidQuad(u.mass,u.I);a=TeamWrenchActuator([u]);rows=[];dt=.01;end=8.
 for k in range(int(end/dt)+1):
  t=k*dt;target=np.array([0.,0.,1.]);Rd=None
  if label=='无载高度阶跃' and t>=1:target[2]=1.1
  if label=='无载水平阶跃' and t>=1:target[0]=.2
  if '滚转' in label or '俯仰' in label:
   angles=[np.deg2rad(3.) if 1<=t<3 else 0,0,0] if '滚转' in label else [0,np.deg2rad(3.) if 1<=t<3 else 0,0]
   Rd=Rotation.from_euler('xyz',angles).as_matrix()
  f,M,Rd=free_position_commands(m.state,u,target,attitude=Rd);F,MM=a.apply([f],[M]);R=rotations(m.state[None,6:10])[0]
  angle=np.degrees(np.arccos(np.clip((np.trace(Rd.T@R)-1)/2,-1,1)))
  rows.append([t,*m.state,*target,*Rd.ravel(),f,F[0],*M,*MM[0],angle])
  if k<int(end/dt):m.step(dt,F[0],MM[0],.001)
 x=np.array(rows);final=x[:,0]>=6;position_error=np.linalg.norm(x[:,1:4]-x[:,14:17],axis=1);attitude_mode=('滚转' in label or '俯仰' in label)
 quat=x[:,7:11];rpy=Rotation.from_quat(quat[:,[1,2,3,0]]).as_euler('xyz',degrees=True);pulse=(x[:,0]>=2)&(x[:,0]<=2.9)
 axis=0 if '滚转' in label else 1;expected_sign=bool(np.mean(rpy[pulse,axis])>0) if attitude_mode else True
 status=bool(np.isfinite(x).all() and (x[final,-1].max()<.5 if attitude_mode else position_error[final].max()<.01) and expected_sign)
 summary={'工况':label,'通过':status,'最终位置误差_米':float(position_error[-1]),'末2秒最大姿态误差_度':float(x[final,-1].max()),'悬停初始实际推力_牛':float(x[0,27]),'最大实际推力_牛':float(x[:,27].max()),'最大姿态误差_度':float(x[:,-1].max()),'指令与执行推力最大差_牛':float(np.max(np.abs(x[:,26]-x[:,27]))),'正姿态指令响应符号正确':expected_sign,'姿态脉冲稳态角_度':float(np.mean(rpy[pulse,axis])) if attitude_mode else None,'姿态实验允许水平漂移':attitude_mode}
 header=['仿真时间_秒']+['无人机'+s for s in FIELDS]+['参考'+s+'_米' for s in 'XYZ']+['期望姿态矩阵%d'%i for i in range(9)]+['指令总推力_牛','执行总推力_牛']+['指令力矩'+s+'_牛米' for s in 'XYZ']+['执行力矩'+s+'_牛米' for s in 'XYZ']+['姿态跟踪角误差_度']
 save(out,header,rows,summary,{'质量_千克':u.mass,'惯量_千克平方米':u.I.tolist(),'推力上限_牛':u.maxF,'控制器':'原SO(3)姿态控制器，位置PD加重力补偿','物理模型':'独立牛顿欧拉RK4无载刚体适配器，不是RotorTM原装无载案例','内环增益':{'Kpe':u.Kpe.tolist(),'Kde':u.Kde.tolist()},'姿态动态':'实际积分，未赋值为期望姿态','执行器':'X四旋翼有界分配，实际推力与力矩同时由旋翼力形成，偏航比0.01米为研究假设，未模拟电机滞后','采样时序':'每行状态在t时刻，控制和执行量作用于[t,t+0.01)区间','dt_s':dt,'substep_s':.001})
 return summary

def coupled_case(out,label,kind,moving,h):
 m,p,u,meta=configurations(kind,h);a=TeamWrenchActuator(u);controls=[controller() for _ in u];rows=[];dt=.01;end=18.;n=m.n
 b=m.geometry()[0];T=np.array(meta['static_tension_N']);staticF=m.body_masses[1:]*m.gravity+T
 derivative=m.derivative(m.state,staticF,np.zeros((n,3)))[:m.body_size].reshape(n+1,13)
 static={'平动力平衡最大残差_牛':float(np.max(np.abs(derivative[:,3:6]*m.body_masses[:,None]))),'转动力矩平衡最大残差_牛米':float(np.max(np.abs(np.einsum('bij,bj->bi',m.inertias,derivative[:,10:13])))),'静态拉力_牛':T.tolist(),'静态推力_牛':staticF.tolist(),'最小静态推力余量_牛':float(np.min(a.max-staticF))}
 header=['仿真时间_秒']+['载荷'+s for s in FIELDS]+['参考'+q+s for q in ['位置','速度','加速度'] for s in 'XYZ']
 for i in range(n):header+=['无人机%d'%(i+1)+s for s in FIELDS]
 for i in range(n):header+=['无人机%d期望姿态矩阵%d'%(i+1,j) for j in range(9)]
 header+=['指令推力%d_牛'%(i+1) for i in range(n)]+['执行推力%d_牛'%(i+1) for i in range(n)]
 header+=['指令力矩%d%s_牛米'%(i+1,s) for i in range(n) for s in 'XYZ']+['执行力矩%d%s_牛米'%(i+1,s) for i in range(n) for s in 'XYZ']
 header+=['载荷端拉力%d_牛'%(i+1) for i in range(n)]+['无人机端拉力%d_牛'%(i+1) for i in range(n)]
 header+=['分配力%d%s_牛'%(i+1,s) for i in range(n) for s in 'XYZ']+['绳端距离%d_米'%(i+1) for i in range(n)]+['弹性伸长%d_米'%(i+1) for i in range(n)]+['实际姿态跟踪误差%d_度'%(i+1) for i in range(n)]
 max_constraint=0.;max_step_error=0.;lastprint=-1
 for k in range(int(end/dt)+1):
  t=k*dt;ref=line_reference(t) if moving else (np.array([0.,0.,1.]),np.zeros(3),np.zeros(3))
  F,M,Rd,mu=coupled_commands(m,p,u,controls,ref);Fa,Ma=a.apply(F,M);b,_,R,points,vel,_=m.geometry();info=m.diagnostics()
  delta=points[:,-1]-points[:,0];length=np.linalg.norm(delta,axis=1);extension=length-m.lengths
  axial_speed=np.sum((vel[:,-1]-vel[:,0])*delta/length[:,None],axis=1)
  predicted=np.where(extension>=0,np.maximum(0,(m.parameters.axial_rigidity*extension+m.parameters.axial_viscosity*axial_speed)/m.lengths),0)
  max_constraint=max(max_constraint,float(np.max(np.abs(predicted-info['bottom_tension']))))
  err=np.degrees(np.arccos(np.clip((np.trace(np.transpose(Rd,(0,2,1))@R[1:],axis1=1,axis2=2)-1)/2,-1,1)))
  rows.append([t,*b[0],*np.concatenate(ref),*b[1:].ravel(),*Rd.ravel(),*F,*Fa,*M.ravel(),*Ma.ravel(),*info['bottom_tension'],*info['top_tension'],*mu.ravel(),*length,*extension,*err])
  if not np.isfinite(rows[-1]).all():raise FloatingPointError('Nonfinite state')
  if k<int(end/dt):m.step(dt,Fa,Ma)
 x=np.array(rows);ix={s:i for i,s in enumerate(header)};get=lambda s:x[:,ix[s]]
 pos=x[:,1:4];ref=x[:,14:17];error=np.linalg.norm(pos-ref,axis=1);speed=np.linalg.norm(x[:,4:7],axis=1);final=x[:,0]>=16
 tilt=np.degrees(np.arccos(np.clip(1-2*(x[:,8]**2+x[:,9]**2),-1,1)))
 tensions=np.column_stack([get('载荷端拉力%d_牛'%(i+1)) for i in range(n)]);forces=np.column_stack([get('执行推力%d_牛'%(i+1)) for i in range(n)])
 sep=min(float(np.linalg.norm(np.column_stack([get('无人机%d'%(i+1)+s+'_米') for s in 'XYZ'])-np.column_stack([get('无人机%d'%(j+1)+s+'_米') for s in 'XYZ']),axis=1).min()) for i in range(n) for j in range(i+1,n)) if n>1 else None
 maxatt=max(float(get('实际姿态跟踪误差%d_度'%(i+1)).max()) for i in range(n))
 passed=bool(error[final].max()<.02 and speed[final].max()<.02 and tilt.max()<1 and tensions.min()>0 and np.min(a.max-forces)>=-1e-10 and (sep is None or sep>.3) and static['平动力平衡最大残差_牛']<1e-8 and static['转动力矩平衡最大残差_牛米']<1e-8)
 summary={'工况':label,'通过':passed,'末2秒最大位置误差_米':float(error[final].max()),'末2秒最大速度_米每秒':float(speed[final].max()),'全程最大位置误差_米':float(error.max()),'全程载荷最大倾角_度':float(tilt.max()),'最小空中拉力_牛':float(tensions.min()),'最大实际推力_牛':float(forces.max()),'最小推力余量_牛':float(np.min(a.max-forces)),'最小机间距_米':sep,'最大机体姿态跟踪误差_度':maxatt,'最大弹性本构力残差_牛':max_constraint,'最大弹性伸长_米':max(float(get('弹性伸长%d_米'%(i+1)).max()) for i in range(n)),'静态平衡':static,'真实积分步长上限_秒':h}
 meta.update({'sampling':'synchronous simulation time from integer control tick; state at t, applied wrench over next interval','actuator':'bounded X quad rotor allocation; declared yaw ratio0.01m, no motor lag','measurement':'ideal timestamped rigid body states and cable forces; direct state snapshot only, no noise or estimator','reference':'0.2m quintic x transfer in4s, hold4s, return4s, hold4s' if moving else 'constant hover [0,0,1]','direction_derivative':'shared cable_direction_state: transverse relative velocity divided by actual endpoint distance'})
 save(out,header,rows,summary,meta);return summary

CASES=[('01_无载高度阶跃','free',None,False,.001),('02_无载水平阶跃','free',None,False,.001),('03_无载滚转脉冲','free',None,False,.001),('04_无载俯仰脉冲','free',None,False,.001),('05_单机吊载悬停','coupled','single',False,.001),('06_单机吊载直线','coupled','single',True,.001),('07_三机对称悬停','coupled','symmetric',False,.001),('08_三机偏心悬停','coupled','eccentric',False,.001),('09_三机对称直线','coupled','symmetric',True,.001),('10_三机偏心直线','coupled','eccentric',True,.001),('11_对称直线半步长','coupled','symmetric',True,.0005),('12_对称直线四分步长','coupled','symmetric',True,.00025),('13_偏心直线半步长','coupled','eccentric',True,.0005),('14_偏心直线四分步长','coupled','eccentric',True,.00025)]
if __name__=='__main__':
 out=Path(sys.argv[1])
 if len(sys.argv)>2:
  spec=next(c for c in CASES if c[0]==sys.argv[2]);label,typ,kind,moving,h=spec;folder=out/label
  if (folder/'中文原始数据.csv').exists():raise FileExistsError('Never overwrite raw runs')
  result=free_case(folder,label[3:]) if typ=='free' else coupled_case(folder,label,kind,moving,h)
  print(json.dumps(result,ensure_ascii=True),flush=True)
 else:
  out.mkdir(parents=True,exist_ok=True)
  if (out/'实验清单.json').exists():raise FileExistsError('Choose a new run folder')
  (out/'实验清单.json').write_text(json.dumps(CASES,ensure_ascii=False,indent=2),encoding='utf-8')
  (out/'源码SHA256.json').write_text(json.dumps({str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in ROOT.rglob('*.py')},ensure_ascii=False,indent=2),encoding='utf-8')
  pending=list(CASES);active=[];status=[]
  while pending or active:
   while pending and len(active)<2:
    spec=pending.pop(0);folder=out/spec[0];folder.mkdir();log=(folder/'执行.log').open('w');proc=subprocess.Popen([sys.executable,__file__,str(out),spec[0]],stdout=log,stderr=subprocess.STDOUT);active.append((spec[0],proc,log));print('START',spec[0],flush=True)
   for item in active[:]:
    label,proc,log=item
    if proc.poll() is not None:log.close();status.append({'工况':label,'退出码':proc.returncode});active.remove(item);print('END',label,proc.returncode,flush=True)
   time.sleep(.2)
  (out/'批次状态.json').write_text(json.dumps(status,ensure_ascii=False,indent=2),encoding='utf-8')
