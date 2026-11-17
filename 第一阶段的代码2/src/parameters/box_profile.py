"""External rigid-box parameters; RotorTM equations remain frozen.

Box/point ballast is a stated research assumption, not measured hardware.
"""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import copy,json
from pathlib import Path
import numpy as np
import yaml
from literature_basis import BASE,validate_inertia
from research_profile import make_parameters
from engineering_profile import inertia_dict,box_triangles,write_stl

DIRECTORY='三机刚性箱体_论文总能力'
PAPER='https://sihaosun.github.io/ScienceRoboticsCAMLs/assets/scirobotics.adu8015_sm.pdf'

def rigid_box(mass=1.4,size=(.6,.5,.3),ballast_mass=0.,ballast_position=(0.,0.,0.)):
    size=np.asarray(size,float);pos=np.asarray(ballast_position,float)
    if size.shape!=(3,) or pos.shape!=(3,) or not np.isfinite(np.r_[mass,size,ballast_mass,pos]).all():raise ValueError('参数必须为有限物理量')
    if mass<=0 or ballast_mass<0 or np.any(size<=0) or np.any(abs(pos)>size/2):raise ValueError('质量/尺寸或箱内配重位置不合理')
    total=mass+ballast_mass;com=ballast_mass*pos/total
    I=mass*np.diag([size[1]**2+size[2]**2,size[0]**2+size[2]**2,size[0]**2+size[1]**2])/12
    for m,d in [(mass,-com),(ballast_mass,pos-com)]:I+=m*(np.dot(d,d)*np.eye(3)-np.outer(d,d))
    # Fixed normalized mounting pattern scales with physical box dimensions.
    anchors=np.array([[.20785,0,.15],[-.10392,.18,.15],[-.10392,-.18,.15]])*size/np.array([.6,.5,.3])-com
    validate_inertia(inertia_dict(I))
    return total,com,I,anchors

def build(destination=None,mass=1.4,size=(.6,.5,.3),ballast_mass=0.,ballast_position=(0,0,0),rope_lengths=(1,1,1),capacity='paper'):
    ropes=np.asarray(rope_lengths,float)
    if ropes.shape!=(3,) or not np.isfinite(ropes).all() or np.any(ropes<=0):raise ValueError('三根绳长必须为正')
    if capacity not in ['paper','proxy']:raise ValueError('未知能力模式')
    dst=Path(destination) if destination is not None else BASE/'参数设置'/DIRECTORY
    m,c,I,a=rigid_box(mass,size,ballast_mass,ballast_position)
    p,mechanism,u,pg,ug,old_audit=make_parameters()
    oldI=validate_inertia(p['inertia']);p['mass']=m;p['inertia']=inertia_dict(I)
    # Preserve local small-angle nominal attitude PD bandwidth, not a new gain search.
    for key in ['rot','ang']:
        for j,axis in enumerate('xyz'):pg[key][axis]*=float(I[j,j]/oldI[j,j])
    mechanism['rho']=[dict(zip('xyz',map(float,v))) for v in a]
    mechanism['cable_length']=ropes.tolist()
    shares=np.linalg.solve(np.vstack([np.ones(3),a[:,1],-a[:,0]]),[m*9.81,0,0])
    maxF=20. if capacity=='paper' else u['num_props']*u['motor_coefficients']*u['max_rpm']**2
    if np.any(shares<=0) or np.any(shares+u['mass']*9.81>=maxF):raise ValueError('竖直初始平衡不可行；不自动改机型或减载')
    dst.mkdir(parents=True,exist_ok=True)
    write_stl(dst/'payload.stl',box_triangles(size,-c))
    p['mesh_path']='payload.stl'
    for name,obj in [('payload.yaml',p),('mechanism.yaml',mechanism),('research600.yaml',u),('payload_gains.yaml',pg),('research600_control_gains.yaml',ug)]:
        (dst/name).write_text(yaml.safe_dump(obj,allow_unicode=True),encoding='utf-8')
    spec={'构型':{'n':3,'label':'三机刚性箱体研究工况'},'文件':{'payload':'payload.yaml','mechanism':'mechanism.yaml','gains':'payload_gains.yaml'},
          '能力接口':{'类型':'论文总推力' if capacity=='paper' else '上游旋翼代理','每机最大总推力_牛':maxF,'来源':PAPER,'限制':'只覆盖合推力/力矩级接口；20N不是持续额定能力，未建立逐电机动态。旋翼系数和机体惯量仍是上游显式代理，不能由它们反算论文电机。'},
          '几何':{'箱体尺寸_米':list(size),'几何中心相对质心_米':(-c).tolist(),'吊点相对质心_米':a.tolist(),'完整旋翼几何已核验':False},
          '设计输入':{'本体质量_千克':mass,'配重质量_千克':ballast_mass,'配重位置相对几何中心_米':list(ballast_position),'绳长_米':ropes.tolist()},
          '静力核算':{'各索拉力_牛':shares.tolist(),'各机悬停总推力_牛':(shares+u['mass']*9.81).tolist(),'最大总推力_牛':maxF},
          '资料应用':{'箱体':'课题设计，均匀刚体+点配重假设，不是论文箱体或实物标定','质心相对几何中心_米':c.tolist(),'惯量_千克平方米':I.tolist(),'惯量推导':'均匀长方体Ixx=m(b²+c²)/12；点配重及本体以平行轴定理移到合质心','无人机':'质量0.6kg/20N总能力来自Sun等补充材料，惯量、外形与电机仍为RotorTM代理','来源':PAPER,'增益':'仅载荷姿态/角速度增益按轴惯量比例迁移；不修改控制律或对象方程','局限':['忽略绳质量和弹性，调用原生松紧/冲击','箱体不是实体接触或气动风模型','顶面吊点间距约0.36m，真实桨盘和绳桨干涉未标定，禁止宣称硬件可行','配重为点质量；实际装载惯量需要实测或CAD']}}
    path=dst/'profile.json';path.write_text(json.dumps(spec,ensure_ascii=False,indent=2),encoding='utf-8')
    (dst/'初始参数.md').write_text('# 三机箱体初始参数与依据\n\n```json\n'+json.dumps(spec,ensure_ascii=False,indent=2)+'\n```\n',encoding='utf-8')
    return path

if __name__=='__main__':print(build())


def build_cascade_profile(destination=None,**physical_inputs):
    """Same plant as build(); explicitly redesign only payload attitude gains."""
    from cascade_design import attitude_gains
    dst=Path(destination) if destination is not None else BASE/'参数设置/三机刚性箱体_级联带宽设计'
    path=build(dst,**physical_inputs)
    payload=yaml.safe_load((dst/'payload.yaml').read_text(encoding='utf-8'))
    ug=yaml.safe_load((dst/'research600_control_gains.yaml').read_text(encoding='utf-8'))
    gains=yaml.safe_load((dst/'payload_gains.yaml').read_text(encoding='utf-8'))
    K,D,wn=attitude_gains(validate_inertia(payload['inertia']),min(ug['xi'].values()))
    gains['rot']=dict(zip('xyz',map(float,K)));gains['ang']=dict(zip('xyz',map(float,D)))
    (dst/'payload_gains.yaml').write_text(yaml.safe_dump(gains,allow_unicode=True),encoding='utf-8')
    spec=json.loads(path.read_text(encoding='utf-8'))
    spec['级联设计']={'公式':'K_R=diag(J)*wn²；K_omega=2*zeta*diag(J)*wn',
        '外环角频率_弧度每秒':wn,'绳向名义角频率_弧度每秒':float(np.sqrt(min(ug['xi'].values()))),
        '频率比例':.25,'阻尼比':1.,'说明':'小角度局部带宽设计；比例与阻尼是工程选择，不冒充论文参数，不证明完整非线性稳定性'}
    spec['资料应用']['增益']='载荷姿态/角速度增益按级联设计字段重建；其余控制增益保留原值。'
    path.write_text(json.dumps(spec,ensure_ascii=False,indent=2),encoding='utf-8')
    (dst/'初始参数.md').write_text('# 三机箱体与级联控制参数\n\n```json\n'+json.dumps(spec,ensure_ascii=False,indent=2)+'\n```\n',encoding='utf-8')
    return path
