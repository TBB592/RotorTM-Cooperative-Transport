"""Isolated vertical checks through frozen native EOM; RK23, no custom physics."""
import sys,json,csv,hashlib
from pathlib import Path
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());sys.path.insert(0,str(R));import project_paths
import numpy as np

def response(loaded=False):
 from synchronous_transport import load_parameters
 from simulation_base import simulation_base
 from basic_transport import BasicMission
 from rotor_tm_utils import utilslib
 from scipy.integrate import solve_ivp
 p,u=load_parameters(R/'参数设置/重载张开队形研究配置/profile.json');p.mass=5.;p.cable_length=1.
 m=simulation_base.__new__(simulation_base);m.pl_params=p;m.uav_params=[u[0]];m.uav_dim_num=13
 x=np.zeros(26 if loaded else 13);x[6]=1.
 if loaded:x[19]=1.;x[15]=1.
 mission=BasicMission(distance=.5);rows=[];total=u[0].mass+(p.mass if loaded else 0.)
 for step in range(1201):
  t=step*.01;ref=mission.sample(t);zref,vref,aref=[v[0] for v in ref[:3]];force=float(np.clip(total*(9.81+aref+4*(zref-x[2])+4*(vref-x[5])),0,u[0].maxF))
  rows.append([t,x[2],zref,x[5],vref,force,abs(np.linalg.norm(x[:3]-x[13:16])-1.) if loaded else 0.])
  if step==1200:break
  def rhs(t,y):
   if not loaded:return m.slack_quadEOM_readonly(y,force,np.zeros(3),0)
   delta=y[:3]-y[13:16];xi=delta/np.linalg.norm(delta)
   d={'xi':xi,'xidot':y[3:6]-y[16:19],'qd_rot':utilslib.QuatToRot(y[19:23]),'qd_quat':y[19:23],'qd_omega':y[23:26],'vel':y[3:6],'qd_vel':y[16:19]}
   return m.taut_ptmass_payload_quadEOM_readonly(t,d,force,np.zeros((3,1)))
  sol=solve_ivp(rhs,(t,t+.01),x,method='RK23',rtol=1e-3,atol=1e-6)
  if not sol.success:raise RuntimeError(sol.message)
  x=sol.y[:,-1]
 return np.asarray(rows)

def main():
 from data_paths import new_run_directory
 from literature_basis import SOURCE
 import matplotlib;matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 from matplotlib.font_manager import FontProperties
 font=FontProperties(fname='/mnt/c/Windows/Fonts/msyh.ttc');results=[]
 for loaded in [False,True]:
  label='单机简单吊载竖直响应' if loaded else '单机无载竖直响应';a=response(loaded);out=new_run_directory(R.parent/'数据','阶段补齐_20261114/'+label)
  with (out/'中文采样数据.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.writer(f);w.writerow(['任务时间_秒','实际高度_米','参考高度_米','实际竖直速度_米每秒','参考竖直速度_米每秒','实际总推力_牛','绳长残差_米']);w.writerows(a)
  summary={'通过':bool(abs(a[-300:,1]-a[-300:,2]).max()<.03 and abs(a[-300:,3]).max()<.03),'最大高度误差_米':float(abs(a[:,1]-a[:,2]).max()),'末三秒高度误差_米':float(abs(a[-300:,1]-a[-300:,2]).max()),'绳长残差峰值_米':float(a[:,6].max()),'单机质量_千克':65.,'载荷质量_千克':5. if loaded else 0.,'方程':'taut_ptmass_payload_quadEOM_readonly' if loaded else 'slack_quadEOM_readonly','原生源码SHA256':hashlib.sha256((SOURCE/'rotor_tm_sim/src/rotor_tm_sim/simulation_base.py').read_bytes()).hexdigest(),'边界':'仅原生竖直基准；外部PD调节总推力，不是水平机动或松绳恢复；使用RK23同方法同容差，无自写RK4'}
  (out/'结果摘要.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8');(out/'实验说明.md').write_text(label+'：上图看高度跟踪，下图看无人机总推力，不是绳索拉力。此基准不替代三机运输、水平抑摆或单机姿态阶跃验收。',encoding='utf-8')
  fig,ax=plt.subplots(2,1,figsize=(9,6),sharex=True);ax[0].plot(a[:,0],a[:,1],label='实际');ax[0].plot(a[:,0],a[:,2],'--',label='参考');ax[0].legend(prop=font);ax[0].set_ylabel('高度（米）',fontproperties=font);ax[1].plot(a[:,0],a[:,5]);ax[1].set_ylabel('总推力（牛）',fontproperties=font);ax[1].set_xlabel('任务时间（秒）',fontproperties=font);fig.suptitle(label,fontproperties=font);fig.tight_layout();fig.savefig(str(out/'单机竖直响应.png'),dpi=140);plt.close(fig)
  results.append({'目录':str(out),'结果':summary})
 (R.parent/'报告/阶段任务落实_20261114/单机原生响应结果.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(results,ensure_ascii=False),flush=True)
if __name__=='__main__':main()
