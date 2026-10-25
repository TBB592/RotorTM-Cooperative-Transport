"""Recovery and parameter checks with shared COM, cable kinematics and bounded rotors."""
from proposal_phase1_core import *
from bounded_actuator import QuadWrenchActuator
from scipy.spatial.transform import Rotation
import sys,json,csv,time,subprocess,hashlib,os
FIELDS=['X_米','Y_米','Z_米','VX_米每秒','VY_米每秒','VZ_米每秒','四元数W','四元数X','四元数Y','四元数Z','角速度X_弧度每秒','角速度Y_弧度每秒','角速度Z_弧度每秒']
def specifications():
 cases=[]
 for kind,zh in [('symmetric','对称'),('eccentric','偏心')]:
  for error in ['平衡','位置偏差','速度偏差','载荷姿态偏差','单机姿态偏差','组合偏差']:
   cases.append(dict(name=zh+'_'+error,kind=kind,error=error,moving=False))
 for param,values in [('mass_scale',[.8,1.2]),('length_scale',[.8,1.2]),('anchor_scale',[.8,1.2])]:
  for val in values:cases.append(dict(name=param+'_'+str(val),kind='symmetric',error='组合偏差',moving=True,overrides={param:val}))
 cases+=[dict(name='偏心_质量绳长组合',kind='eccentric',error='组合偏差',moving=True,overrides={'mass_scale':1.1,'length_scale':1.1}),dict(name='基准_有界旋翼直线',kind='symmetric',error='平衡',moving=True)]
 cases += [dict(name='对称_'+e,kind='symmetric',error=e,moving=False) for e in ['独立绳摆偏差','载荷相对速度','载荷角速度偏差','单机角速度偏差']]
 return cases

def perturb(model,kind):
 b=model.geometry()[0];qxy=lambda r:np.r_[r.as_quat()[3],r.as_quat()[:3]]
 if kind in ['位置偏差','组合偏差']:b[:,:3]+=[.03,-.02,.02]
 if kind in ['速度偏差','组合偏差']:b[:,3:6]+=[.02,.01,-.01]
 if kind in ['载荷姿态偏差','组合偏差']:
  rot=Rotation.from_euler('xyz',[2,-1,1],degrees=True);center=b[0,:3].copy();b[1:,:3]=center+(b[1:,:3]-center)@rot.as_matrix().T;b[0,6:10]=qxy(rot)
 if kind in ['单机姿态偏差','组合偏差']:b[1,6:10]=qxy(Rotation.from_euler('xyz',[3,-2,1],degrees=True))
 if kind=='独立绳摆偏差':
  anchors=b[0,:3]+model.rho;rot=Rotation.from_euler('y',2,degrees=True).as_matrix();b[1:,:3]=anchors+(b[1:,:3]-anchors)@rot.T
 if kind=='载荷相对速度':b[0,3:6]=[.02,.01,0]
 if kind=='载荷角速度偏差':b[0,10:13]=[.01,.02,.01]
 if kind=='单机角速度偏差':b[1,10:13]=[.03,.02,.01]

def run_case(folder,c):
 if (folder/'中文原始数据.csv').exists() or (folder/'配置与初态.json').exists():raise FileExistsError('Preserve recorded case; choose a new batch directory')
 m,p,u,meta=configurations(c['kind'],c.get('substep',.001),c.get('overrides'));perturb(m,c['error']);initial=m.state.copy();act=[QuadWrenchActuator(x.arm_length,x.maxF,.01) for x in u];ctrl=[controller() for _ in u];n=m.n;dt=.01;end=24.;rows=[]
 headers=['仿真时间_秒']+['载荷'+x for x in FIELDS]
 for i in range(n):headers+=['无人机%d'%(i+1)+x for x in FIELDS]
 headers+=['参考位置'+x+'_米' for x in 'XYZ']
 for i in range(n):headers+=['指令推力%d_牛'%(i+1),'实际推力%d_牛'%(i+1)]+['指令力矩%d%s_牛米'%(i+1,x) for x in 'XYZ']+['实际力矩%d%s_牛米'%(i+1,x) for x in 'XYZ']+['旋翼%d_%d_牛'%(i+1,j+1) for j in range(4)]+['绳方向角速度%d_每秒'%(i+1),'实际拉力%d_牛'%(i+1),'无人机姿态跟踪%d_度'%(i+1),'绳长%d_米'%(i+1)]
 failure=None
 try:
  for k in range(int(end/dt)+1):
   t=k*dt;ref=line_reference(t) if c['moving'] else (np.array([0.,0.,1.]),np.zeros(3),np.zeros(3))
   F,M,Rd,mu=coupled_commands(m,p,u,ctrl,ref);outputs=[a.apply(f,v) for a,f,v in zip(act,F,M)];Fa=np.array([x[0] for x in outputs]);Ma=np.array([x[1] for x in outputs]);b,_,R,points,vel,_=m.geometry();info=m.diagnostics();row=[t,*b[0],*b[1:].ravel(),*ref[0]]
   for i in range(n):
    q,dq=cable_direction_state(points[i,-1]-points[i,0],vel[i,-1]-vel[i,0]);e=np.degrees(np.arccos(np.clip((np.trace(Rd[i].T@R[i+1])-1)/2,-1,1)))
    row+=[F[i],Fa[i],*M[i],*Ma[i],*outputs[i][2],np.linalg.norm(np.cross(q,dq)),info['bottom_tension'][i],e,np.linalg.norm(points[i,-1]-points[i,0])]
   rows.append(row)
   if not np.isfinite(row).all():raise FloatingPointError('Nonfinite state')
   if np.linalg.norm(b[0,:3]-ref[0])>2:raise RuntimeError('Divergence; preserve failure')
   if k<int(end/dt):m.step(dt,Fa,Ma)
 except Exception as e:failure=repr(e)
 folder.mkdir(parents=True,exist_ok=True)
 with (folder/'中文原始数据.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.writer(f);w.writerow(headers);w.writerows(rows)
 meta.update(case=c,initial_state=initial.tolist(),bounded_actuator={'layout':'X research assumption','arm_length_m':u[0].arm_length,'yaw_ratio_m':.01,'yaw_ratio_measured':False,'per_rotor_max_N':act[0].max_force,'motor_lag_s':0},failure=failure,nominal_parameters_source='independent matching configuration')
 (folder/'配置与初态.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8')
 print(c['name'],len(rows),'failure',failure,flush=True)

if __name__=='__main__':
 folder=Path(sys.argv[1]);cases=specifications()
 if len(sys.argv)>2:
  c=cases[int(sys.argv[2])];run_case(folder/('%02d_'%(int(sys.argv[2])+1)+c['name']),c)
 else:
  folder.mkdir(parents=True,exist_ok=True)
  if (folder/'实验清单.json').exists():raise FileExistsError('New batch folder required')
  (folder/'实验清单.json').write_text(json.dumps(cases,ensure_ascii=False,indent=2),encoding='utf-8')
  files=list(ROOT.rglob('*.py'))+list(ROOT.rglob('*.yaml'));(folder/'源码与参数SHA256.json').write_text(json.dumps({str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},ensure_ascii=False,indent=2),encoding='utf-8')
  pending=list(range(len(cases)));active=[];status=[]
  while pending or active:
   while pending and len(active)<2:
    idx=pending.pop(0);log=(folder/('工况%02d.log'%(idx+1))).open('w');p=subprocess.Popen([sys.executable,__file__,str(folder),str(idx)],stdout=log,stderr=subprocess.STDOUT);active.append((idx,p,log));print('START',idx+1,cases[idx]['name'],flush=True)
   for item in active[:]:
    i,p,log=item
    if p.poll() is not None:log.close();active.remove(item);status.append({'index':i,'exit':p.returncode});print('END',i+1,p.returncode,flush=True)
   time.sleep(.2)
  (folder/'批次状态.json').write_text(json.dumps(status,indent=2),encoding='utf-8')
