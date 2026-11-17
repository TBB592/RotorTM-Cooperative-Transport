import sys,json
from pathlib import Path
import numpy as np
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());sys.path.insert(0,str(R));import project_paths
from synchronous_transport import load_parameters,UpstreamPlant
from rotor_tm_utils import utilslib
p,u=load_parameters(R/'参数设置/重载张开队形研究配置/profile.json');plant=UpstreamPlant(p,u);x=plant.state.copy();rot=utilslib.QuatToRot(x[6:10]);out=[]
for force,torque in [(np.zeros(3),np.zeros(3)),(np.array([0.,10.,0.]),np.array([1.,0.,0.]))]:
 plant.model.ext_force=force;plant.model.ext_torque=torque;dx=plant.integration.consistent_rhs(0,x);cables=[]
 for i,vehicle in enumerate(u):
  k=13*(i+1);ri=utilslib.QuatToRot(x[k+6:k+10]);cables.append(ri@np.array([0,0,plant.model.uav_F[i]])-vehicle.mass*(dx[k+3:k+6]+np.array([0,0,vehicle.grav])))
 fr=p.mass*(dx[3:6]+np.array([0,0,p.grav]))-np.sum(cables,axis=0)-force
 mr=p.I@dx[10:13]+np.cross(x[10:13],p.I@x[10:13])-sum(np.cross(p.rho_vec_list[:,i],rot.T@f) for i,f in enumerate(cables))-torque
 out.append({'注入力_牛':force.tolist(),'注入力矩_牛米':torque.tolist(),'载荷平动力平衡残差_牛':fr.tolist(),'载荷转动力平衡残差_牛米':mr.tolist()})
D=R.parent/'报告/开题对照与自查_20261114';(D/'原生外力接口物理核查.json').write_text(json.dumps(out,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(out,ensure_ascii=False))
