"""Build external RotorTM parameter files from traceable source data.

Does not modify RotorTM equations, controller implementation or integrator.
Manufacturer dimensions/mass are distinct from engineering inertia estimates.
"""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
from pathlib import Path
import json,hashlib,struct,re
import numpy as np
import yaml
import xml.etree.ElementTree as ET
from literature_basis import BASE,SOURCE,validate_inertia

def motor_kf_rpm(k_rad):return k_rad*(2*np.pi/60)**2

def thrust_margin(uav_mass,max_thrust,payload_mass,n):
    return 1-(uav_mass+payload_mass/n)*9.81/max_thrust

def shell_inertia(mass,outer,inner):
    a=np.asarray(outer,dtype=float);b=np.asarray(inner,dtype=float)
    if mass<=0 or np.any(b<=0) or np.any(a<=b):raise ValueError('无效空心箱尺寸或质量')
    def box(d):return np.diag([d[1]**2+d[2]**2,d[0]**2+d[2]**2,d[0]**2+d[1]**2])/12
    return mass*(np.prod(a)*box(a)-np.prod(b)*box(b))/(np.prod(a)-np.prod(b))

def combine_rigid_bodies(parts):
    mass=sum(m for m,_,_ in parts);com=sum(m*np.asarray(c) for m,c,_ in parts)/mass
    I=np.zeros((3,3))
    for m,c,J in parts:
        d=np.asarray(c)-com;I+=J+m*(np.dot(d,d)*np.eye(3)-np.outer(d,d))
    return mass,com,I

def inertia_dict(I):return {'I'+a+b:float(I[i,j]) for i,a in enumerate('xyz') for j,b in enumerate('xyz')}

def stl_triangles(path):
    raw=Path(path).read_bytes()
    n=struct.unpack_from('<I',raw,80)[0] if len(raw)>=84 else -1
    if len(raw)==84+50*n:
        return np.array([struct.unpack_from('<9f',raw,84+50*i+12) for i in range(n)]).reshape((-1,3,3))
    vals=re.findall(rb'\bvertex\s+([-+.\deE]+)\s+([-+.\deE]+)\s+([-+.\deE]+)',raw)
    if not vals:raise ValueError('无法读取原版框架STL')
    return np.array(vals,dtype=float).reshape((-1,3,3))

def box_triangles(size,center):
    vertices=np.array([[x,y,z] for x in [-1,1] for y in [-1,1] for z in [-1,1]])*np.asarray(size)/2+center
    faces=[(0,1,3),(0,3,2),(4,6,7),(4,7,5),(0,4,5),(0,5,1),(2,3,7),(2,7,6),(0,2,6),(0,6,4),(1,5,7),(1,7,3)]
    return vertices[np.array(faces)]

def write_stl(path,triangles):
    with Path(path).open('wb') as f:
        f.write(b'Engineering visualization only; nominal box and upstream frame'.ljust(80,b' '));f.write(struct.pack('<I',len(triangles)))
        for tri in triangles:
            normal=np.cross(tri[1]-tri[0],tri[2]-tri[0]);normal/=max(np.linalg.norm(normal),1e-20)
            f.write(struct.pack('<12fH',*(list(normal)+tri.flatten().tolist()),0))

def px4_proxy():
    from scipy.spatial.transform import Rotation
    ref=BASE.parent/'参考文献/分类调研_20261031/05_机型与开源参数'
    body_path=ref/'PX4_x500_base_刚体与几何.sdf';motor_path=ref/'PX4_x500_电机模型.sdf'
    model=ET.parse(body_path).getroot().find('model');parts=[];meshes=[];rotor_envelopes=[]
    for link in model.findall('link'):
        def pose(node):
            v=np.fromstring(node.findtext('pose','0 0 0 0 0 0'),sep=' ')
            return v[:3],Rotation.from_euler('xyz',v[3:]).as_matrix()
        p,R=pose(link);inertial=link.find('inertial')
        if inertial is not None:
            c,Q=pose(inertial);el=inertial.find('inertia');J=np.zeros((3,3))
            for i,a in enumerate('xyz'):
                for j,b in enumerate('xyz'):J[i,j]=float(el.findtext('i'+min(a,b)+max(a,b),'0'))
            parts.append((float(inertial.findtext('mass')),p+R@c,R@Q@J@Q.T@R.T))
        for collision in link.findall('collision'):
            box=collision.find('geometry/box/size')
            if box is not None:
                size=np.fromstring(box.text,sep=' ');c,Q=pose(collision)
                meshes.append(np.einsum('ij,nkj->nki',R@Q,box_triangles(size,np.zeros(3)))+p+R@c)
                if link.get('name','').startswith('rotor_'):rotor_envelopes.append((p+R@c,float(np.linalg.norm(size)/2)))
    mass,com,I=combine_rigid_bodies(parts)
    motors=ET.parse(motor_path).getroot().find('model').findall('plugin')
    motor=next(p for p in motors if p.find('motorConstant') is not None)
    k_rad=float(motor.findtext('motorConstant'));omega=float(motor.findtext('maxRotVelocity'))
    arm=float(np.linalg.norm(np.fromstring(model.find("link[@name='rotor_0']/pose").text,sep=' ')[:2]))
    radius=max(float(np.linalg.norm(p-com)+r) for p,r in rotor_envelopes)
    # Original RotorTM displays every vehicle mesh at scale 0.5; this file
    # compensates only that display scale, without modifying physical geometry.
    return dict(uav_name='x500',mass=mass,inertia=inertia_dict(I),arm_length=arm,max_angle=80,num_props=4,
                max_rpm=omega*60/(2*np.pi),min_rpm=0,motor_coefficients=motor_kf_rpm(k_rad)),com,I,np.concatenate(meshes)-com,radius,

def build():
    dst=BASE/'参数设置/资料驱动三机保护箱_X500';dst.mkdir(parents=True,exist_ok=True)
    src=SOURCE/'rotor_tm_config/config'
    frame=yaml.safe_load((src/'load_params/triangular_payload.yaml').read_text())
    mechanism=yaml.safe_load((src/'attach_mechanism/cable/3_robots_triangular_payload_1m.yaml').read_text())
    uav,uav_com,uav_I,uav_mesh,uav_radius=px4_proxy()
    uav_mesh_path=dst/'PX4_X500碰撞几何显示近似.stl';write_stl(uav_mesh_path,uav_mesh*2);uav['mesh_path']=uav_mesh_path.as_uri()
    case_mass=.95;outer=np.array([.296,.212,.096]);inner=np.array([.268,.153,.080]);scale=1.6
    case_center=np.array([0.,0.,.01125*scale+outer[2]/2])
    frame_I_original=validate_inertia(frame['inertia']);frame_I=frame_I_original*scale**5
    mass,com,I=combine_rigid_bodies([(frame['mass']*scale**3,np.zeros(3),frame_I),(case_mass,case_center,shell_inertia(case_mass,outer,inner))])
    validate_inertia(inertia_dict(I))
    mesh=dst/'保护箱与原版框架_外形近似.stl'
    tri=stl_triangles(SOURCE/'rotor_tm_sim/mesh/triangular_payload.STL')
    write_stl(mesh,np.concatenate([tri*scale-com,box_triangles(outer,case_center-com)]))
    payload={'mass':float(mass),'inertia':inertia_dict(I),'mesh_path':mesh.as_uri()}
    for rho in mechanism['rho']:
        for j,a in enumerate('xyz'):rho[a]=float(rho[a]*scale-com[j])
    mechanism['robot_list']=['x500']*3
    gains=yaml.safe_load((src/'control_params/triangular_payload_cooperative_cable_gains.yaml').read_text())
    # Preserve the upstream local attitude PD bandwidth in I*theta_ddot=-K*theta-D*theta_dot.
    for key in ['rot','ang']:
        for j,a in enumerate('xyz'):gains[key][a]=float(gains[key][a]*I[j,j]/frame_I_original[j,j])
    uav_gains=yaml.safe_load((src/'control_params/hummingbird_control_gains.yaml').read_text())
    old_I=validate_inertia(yaml.safe_load((src/'uav_params/hummingbird.yaml').read_text())['inertia'])
    for key in ['rot','ang']:
        for j,a in enumerate('xyz'):uav_gains[key][a]=float(uav_gains[key][a]*uav_I[j,j]/old_I[j,j])
    for name,obj in [('payload.yaml',payload),('mechanism.yaml',mechanism),('payload_gains.yaml',gains),('x500.yaml',uav),('x500_control_gains.yaml',uav_gains)]:
        (dst/name).write_text(yaml.safe_dump(obj,allow_unicode=True),encoding='utf-8')
    maxforce=uav['num_props']*uav['motor_coefficients']*uav['max_rpm']**2
    if thrust_margin(uav['mass'],maxforce,mass,3)<.2:raise ValueError('三机名义静态余量低于本配置预先采用的20%研究门槛，未生成可启用配置')
    anchors=np.array([[r[a] for a in 'xyz'] for r in mechanism['rho']])
    nominal_gap=min(np.linalg.norm(anchors[i]-anchors[j]) for i in range(3) for j in range(i))-2*uav_radius
    if nominal_gap<=0:raise ValueError('名义悬停扫掠包络重叠，未生成可启用配置')
    source_pdf=BASE.parent/'参考文献/分类调研_20261031/13_实际接入依据_20261101/Peli_2025官方目录.pdf'
    if not source_pdf.exists():raise ValueError('缺少已核对的厂家目录，不能生成可用资料配置')
    applied={'运输对象':'Peli1170空保护箱（含泡棉，未含物资）固定在原版框架1.6倍等比例几何代理上；工程验证候选，非已制造认证总成',
      '厂家参数':{'箱体质量_千克':case_mass,'外尺寸_米':outer.tolist(),'内尺寸_米':inner.tolist(),'来源':'https://media.peli.com/docs/catalogs/peli-2025-catalogue-protector.pdf','PDF页码':7,'印刷页码':'12','SHA256':hashlib.sha256(source_pdf.read_bytes()).hexdigest(),'精度说明':'目录公斤值存在四舍五入，与磅值不完全等价；未冒充精密测量'},
      '估计参数':{'箱体惯量':'均匀等效空心长方体，外体减内体；忽略把手、铰链、泡棉和壁厚变化，不是厂家实测','箱体安装中心_原框架坐标_米':case_center.tolist(),'总成质心_原框架坐标_米':com.tolist(),'惯量与吊点':'平行轴定理合成，并将原版吊点平移到新总成质心坐标','控制增益':'载荷姿态/角速度增益按各轴总惯量比例归一，保持小角度PD局部带宽；其余原版增益不改，此为工程推导而非厂家整定'},
      '框架代理':{'几何缩放':scale,'质量缩放':'s^3','惯量缩放':'s^5','假设':'相同密度、全部尺寸等比例；由原版CAD参数推导，并非实物称量。框架增大用于避免把大机型强行放在小吊点间距上。','质量_千克':frame['mass']*scale**3},
      '机型来源':{'候选':'PX4官方X500 SDF的等效刚体代理，非Holybro实物已标定机型','来源URL':['https://github.com/PX4/PX4-gazebo-models/blob/main/models/x500/model.sdf','https://github.com/PX4/PX4-gazebo-models/blob/main/models/x500_base/model.sdf'],'源文件SHA256':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (BASE.parent/'参考文献/分类调研_20261031/05_机型与开源参数').glob('*.sdf')},'单机质量_千克':uav['mass'],'合并方式':'base_link及4个rotor质量与平行轴惯量，旋翼相对转动按固定姿态近似，原版RotorTM不包含Gazebo电机动态插件','推力系数单位换算':'KF_rpm=KF_rad*(2*pi/60)^2','max_angle说明':'80度沿用原版参数接口，不是厂家任务允许倾角或安全操作界限','名义最大合推力_牛':maxforce,'余量按固定对称悬停估计':{str(n)+'架':thrust_margin(uav['mass'],maxforce,mass,n) for n in [1,2,3]},'名义旋翼扫掠包络半径_米':uav_radius,'名义悬停包络最小间隙_米':nominal_gap,'选三机依据':'采用20%名义静态推力余量研究门槛；最终以计算值及附加质量审核为准，不是行业强制标准。三机为用户当前研究设定，不据此宣称最少机数。'},
      '任务设计':{'用途':'小型敏感物品箱的局部转运验证；先空箱校核，后续再加入有质量来源的内装物','圆周半径_米':1.,'周期_秒':20.,'匀速参考速度_米每秒':2*np.pi/20,'设计依据':'原版平滑圆周轨迹，采用较低速度起步；速度是项目设计值，不是厂家测得或已确定的灾区运输需求','期望保持':'水平姿态原版参考；允许倾角尚需任务验收定义'},
      '未覆盖':['吊带托架和固定件的实际附加质量、强度与认证','真实质心/惯量测量','全几何碰撞与桨叶间隙','气流相互作用','真实电机饱和及传感器误差'],
      '拒绝Hummingbird实机搭配':'Clearpath保存的产品数据表最大载荷200g/机，原1200总成每机约493g，超出产品指标；先前两次仅保留为科研参数仿真，不能推荐实机。',
      '公开资料实际作用':'厂家箱体质量尺寸写入载荷；PX4质量惯量/电机系数写入外部UAV参数；CAD缩放、坐标变换、静态推力核算与增益归一写入配置；原版控制律和动力学不改'}
    profile={'构型':{'n':3,'label':'资料驱动三机X500保护箱候选'},'文件':{'payload':'payload.yaml','mechanism':'mechanism.yaml','gains':'payload_gains.yaml'},'任务':{'半径_米':1.,'周期_秒':20.,'终点保持_秒':5.},'资料应用':applied}
    (dst/'profile.json').write_text(json.dumps(profile,ensure_ascii=False,indent=2),encoding='utf-8')
    (dst/'资料如何进入参数.md').write_text('# 资料直接应用表\n\n```json\n'+json.dumps(applied,ensure_ascii=False,indent=2)+'\n```\n\n本配置是混合来源、明确假设的工程候选，不标为完整实测数字孪生。物理方程与控制器继续调用原版RotorTM。',encoding='utf-8')
    print(dst/'profile.json');return dst/'profile.json'

if __name__=='__main__':build()
