from pathlib import Path
import sys,json,yaml,numpy as np,hashlib,datetime
r=Path(__file__).resolve().parents[2];p=r.parent.parent
sys.path[:0]=[str(r/'rotor_tm_sim/src/rotor_tm_sim'),str(p/'第一阶段的代码')]
from stage1_support import add_point_ballast
from data_paths import new_run_directory
out=Path(sys.argv[1]) if len(sys.argv)>1 else new_run_directory(p/'数据','第一阶段补齐验证');out.mkdir(parents=True,exist_ok=True)
if (out/'实验清单.json').exists():raise FileExistsError('Choose a new empty experiment folder; do not overwrite existing data')
c=r/'rotor_tm_config/config';base=yaml.safe_load((c/'load_params/triangular_payload.yaml').read_text());mech=yaml.safe_load((c/'attach_mechanism/cable/3_robots_triangular_payload_1m.yaml').read_text())
I=np.array([[base['inertia']['I'+a+b] for b in 'xyz'] for a in 'xyz']);anchors=np.array([[a[k] for k in 'xyz'] for a in mech['rho']])
for name,pos in [('中心配重',[0,0,0]),('偏心配重',[.15,0,0])]:
 m,cg,In,rho,offset=add_point_ballast(base['mass'],I,anchors,.0556,pos)
 load=dict(base);load.update(mass=m,inertia={'I'+a+b:float(In[i,j]) for i,a in enumerate('xyz') for j,b in enumerate('xyz')},mesh_offset=offset.tolist())
 mechanism=dict(mech);mechanism['rho']=[dict(zip('xyz',map(float,v))) for v in rho]
 for suffix,d in [('载荷',load),('吊点',mechanism)]: (out/(name+suffix+'.yaml')).write_text(yaml.safe_dump(d,allow_unicode=True),encoding='utf-8')
 (out/(name+'力学定义.json')).write_text(json.dumps({'基础质量_千克':base['mass'],'配重质量_千克':.0556,'配重位置_原坐标系_米':pos,'新质心_原坐标系_米':cg.tolist(),'新吊点_质心系_米':rho.tolist(),'新惯量_千克平方米':In.tolist(),'网格原点_质心系_米':offset.tolist(),'假设':'点配重，忽略配重自身惯量；绳索端点质量补偿由原动力学另行计算'},ensure_ascii=False,indent=2),encoding='utf-8')
cases=[dict(name='01_增重原切换',load='中心配重',nominal=False,blend=0),dict(name='02_增重平滑切换',load='中心配重',nominal=False,blend=3),dict(name='03_偏心已知',load='偏心配重',nominal=True,blend=3),dict(name='04_偏心失配',load='偏心配重',nominal=False,blend=3),dict(name='05_基准',blend=3),dict(name='06_横向外力',blend=3,external=True)]
for seed in [11,22,33]:cases.append(dict(name='07_测量误差_种子'+str(seed),blend=3,noise=True,seed=seed))
cases.append(dict(name='08_偏心外力误差组合',load='偏心配重',nominal=False,blend=3,external=True,noise=True,seed=11))
(out/'实验清单.json').write_text(json.dumps(cases,ensure_ascii=False,indent=2),encoding='utf-8')
(out/'运行前协议.md').write_bytes((r/'docs/stage1/2026-10-24-补齐设计与实施计划.md').read_bytes())

separated=[dict(name='09_仅噪声_种子11',blend=3,noise=True,delay=0,seed=11),dict(name='10_仅时延20毫秒',blend=3,delay=.02),dict(name='11_噪声时延5毫秒',blend=3,noise=True,delay=.005,seed=11)]
extra=[dict(name='12_仅噪声_种子22',blend=3,noise=True,delay=0,seed=22),dict(name='13_仅噪声_种子33',blend=3,noise=True,delay=0,seed=33),dict(name='14_偏心已知外力噪声',load='偏心配重',nominal=True,blend=3,external=True,noise=True,delay=0,seed=11),dict(name='15_偏心失配外力噪声',load='偏心配重',nominal=False,blend=3,external=True,noise=True,delay=0,seed=11)]
for name,records in [('分离实验清单.json',separated),('追加实验清单.json',extra)]:
 (out/name).write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')

print(str(out))
