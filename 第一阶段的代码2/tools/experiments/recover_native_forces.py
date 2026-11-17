"""Read-only recorded-state replay. Not sensor hardware or force feedback."""
import sys,json,csv,tempfile,hashlib
from pathlib import Path
import numpy as np,yaml
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());sys.path.insert(0,str(R));import project_paths
from core_charts import columns
from synchronous_transport import load_parameters,UpstreamPlant
from rotor_tm_utils import utilslib

def read_native_columns(path):
 with Path(path).open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
 def number(v):return 1. if v=='True' else 0. if v=='False' else float(v)
 return {k:np.array([number(row[k]) for row in rows]) for k in rows[0]} if rows else {}

def recover(folder):
 folder=Path(folder);cfg=json.loads((folder/'初始参数与来源.json').read_text(encoding='utf-8'))
 if 'native_wrench.py' not in cfg.get('外部控制源码SHA256',{}):raise ValueError('此工具仅重放带物理外力接口校正证据的新批次')
 for name in ['native_wrench.py','native_propagation.py']:
  if hashlib.sha256(project_paths.source_file(name).read_bytes()).hexdigest()!=cfg['外部控制源码SHA256'][name]:raise ValueError('重放源码与当次运行快照不同：'+name)
 original=folder/'原生物理状态.csv';digest=hashlib.sha256(original.read_bytes()).hexdigest();c=read_native_columns(original);env=columns(folder/'廊道扰动与几何检查.csv');times=c['任务时间_秒'];lookup={round(t,6):k for k,t in enumerate(env['任务时间_秒'])}
 with tempfile.TemporaryDirectory() as tmp:
  d=Path(tmp);(d/'profile.json').write_text(json.dumps(cfg['真实参数组']),encoding='utf-8')
  for name,v in cfg['真实配置文件快照'].items():(d/name).write_text(yaml.safe_dump(v),encoding='utf-8')
  pp,u=load_parameters(d/'profile.json');mass=cfg['真实载荷质量_千克'];pp.I*=mass/pp.mass;pp.mass=mass;pp.invI=np.linalg.inv(pp.I);plant=UpstreamPlant(pp,u)
 n=len(u);rows=[]
 for k,t in enumerate(times):
  if t<0:continue
  x=np.array([c['原版状态向量第%d项'%j][k] for j in range(13*(n+1))]);plant.state=x.copy();m=plant.model
  m.cable_is_slack=np.array([c['无人机%d绳索松弛'%(i+1)][k] for i in range(n)])
  m.uav_F=np.array([c['无人机%d实际总推力_牛'%(i+1)][k] for i in range(n)]);m.uav_M=np.array([[c['无人机%d实际总力矩%s_牛米'%(i+1,a)][k] for a in 'XYZ'] for i in range(n)]).T
  j=lookup[round(float(t),6)];f=np.array([env['外力世界系'+a+'_牛'][j] for a in 'XYZ']);torque=np.array([env['外力矩机体系'+a+'_牛米'][j] for a in 'XYZ']);m.physical_payload_wrench=(f,torque);dx=plant.integration.consistent_rhs(float(c['物理时间_秒'][k]),x)
  rot=utilslib.QuatToRot(x[6:10]);forces=[];tensions=[];row=[float(t),*x[10:13]]
  for i,v in enumerate(u):
   b=13*(i+1);Ri=utilslib.QuatToRot(x[b+6:b+10]);force=Ri@np.array([0,0,m.uav_F[i]])-v.mass*(dx[b+3:b+6]+[0,0,v.grav]);q=x[b:b+3]-(x[:3]+rot@pp.rho_vec_list[:,i]);q/=np.linalg.norm(q);tension=float(q@force);forces.append(force);tensions.append(tension)
   row.extend([*force,*rot.T@force,tension,float(not m.cable_is_slack[i] and tension>1e-5)])
  fr=pp.mass*(dx[3:6]+[0,0,pp.grav])-np.sum(forces,axis=0)-f;mr=pp.I@dx[10:13]+np.cross(x[10:13],pp.I@x[10:13])-sum(np.cross(pp.rho_vec_list[:,i],rot.T@a) for i,a in enumerate(forces))-torque
  row.extend([*fr,*mr]);rows.append(row)
 header=['任务时间_秒']+['载荷机体系角速度'+a+'_弧度每秒' for a in 'XYZ']
 for i in range(1,n+1):header+=['挂点%d作用于载荷的世界力%s_牛'%(i,a) for a in 'XYZ']+['挂点%d作用于载荷的体坐标力%s_牛'%(i,a) for a in 'XYZ']+['挂点%d沿绳拉力_牛'%i,'挂点%d张紧有效'%i]
 header+=['载荷平动平衡残差'+a+'_牛' for a in 'XYZ']+['载荷转动平衡残差'+a+'_牛米' for a in 'XYZ']
 with (folder/'挂点受力离线重放.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.writer(f);w.writerow(header);w.writerows(rows)
 a=np.asarray(rows);summary={'样本数':len(rows),'原生状态CSV_SHA256':digest,'各挂点拉力范围_牛':[[float(a[:,4+8*i+6].min()),float(a[:,4+8*i+6].max())] for i in range(n)],'平动力平衡残差模峰值_牛':float(np.linalg.norm(a[:,-6:-3],axis=1).max()),'转动力平衡残差模峰值_牛米':float(np.linalg.norm(a[:,-3:],axis=1).max()),'性质':'保存状态和实际输入的原生方程离线重放，不是硬件实测，不是新的运输轨迹，未作为飞控反馈。惯量、载荷和能力仍为研究配置。'}
 (folder/'挂点受力核查.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
 import matplotlib;matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 from matplotlib import font_manager
 font=font_manager.FontProperties(fname='/mnt/c/Windows/Fonts/msyh.ttc')
 if hasattr(font_manager.fontManager,'addfont'):font_manager.fontManager.addfont('/mnt/c/Windows/Fonts/msyh.ttc')
 plt.rcParams['axes.unicode_minus']=False
 fig,axes=plt.subplots(n,1,figsize=(10,7),sharex=True,sharey=True)
 for i,ax in enumerate(np.atleast_1d(axes)):ax.plot(a[:,0],a[:,4+8*i+6]);ax.set_ylabel('挂点%d拉力（牛）'%(i+1),fontproperties=font);ax.grid(alpha=.25)
 axes[-1].set_xlabel('任务时间（秒）',fontproperties=font);fig.suptitle('原生记录离线重放拉力 非硬件测量',fontproperties=font);fig.tight_layout();fig.savefig(folder/'挂点受力_三机分图.png',dpi=140);plt.close(fig)
 (folder/'挂点受力图说明.md').write_text('每个子图为一个挂点沿绳方向的拉力，单位牛。来自保存状态和实际输入在原生方程中的反作用力重放；不是期望拉力，也不是硬件传感器。加减速、转弯及扰动会改变受力。原始状态CSV哈希保持不变。当前仅用于离线物理核查，尚未接入闭环。',encoding='utf-8')
 assert hashlib.sha256(original.read_bytes()).hexdigest()==digest
 return summary
if __name__=='__main__':print(json.dumps(recover(sys.argv[1]),ensure_ascii=False))
