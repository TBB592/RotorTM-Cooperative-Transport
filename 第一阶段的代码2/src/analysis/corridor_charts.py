"""Recorded corridor evidence charts; never rewrites raw records."""
from pathlib import Path
import numpy as np

def export_corridor(folder,c,config,save):
 task=config.get('任务',{});env=task.get('环境')
 if env is None:return
 import matplotlib.pyplot as plt
 from mpl_toolkits.mplot3d.art3d import Poly3DCollection
 t=c['任务时间_秒'];p=np.column_stack([c['载荷实际'+a+'_米'] for a in 'XYZ']);r=np.column_stack([c['载荷参考'+a+'_米'] for a in 'XYZ'])
 fig=plt.figure(figsize=(11,7));ax=fig.add_subplot(111,projection='3d')
 for box in env['障碍包围盒_米']:
  lo,hi=np.asarray(box);v=np.array([[x,y,z] for x in [lo[0],hi[0]] for y in [lo[1],hi[1]] for z in [lo[2],hi[2]]]);faces=[[v[j] for j in face] for face in [(0,1,3,2),(4,5,7,6),(0,4,5,1),(2,6,7,3),(0,2,6,4),(1,3,7,5)]];ax.add_collection3d(Poly3DCollection(faces,alpha=.14,facecolor='gray',edgecolor='gray'))
 mountain=env.get('山地')
 extra_bounds=[]
 if mountain:
  from mountain_mission import height
  bounds=env.get('地图范围_米',[-10,-60,-12,210,60,90]);xx,yy=np.meshgrid(np.linspace(bounds[0],bounds[3],94),np.linspace(bounds[1],bounds[4],50));zz=height(np.stack([xx,yy],axis=-1),mountain)
  ax.plot_surface(xx,yy,zz,color='#6b975d',alpha=.3,linewidth=0);extra_bounds.extend(np.stack([xx,yy,zz],axis=-1).reshape(-1,3))
 for cx,cy,rad,z0,z1 in env.get('圆柱障碍_米',[]):
  aa,zz=np.meshgrid(np.linspace(0,2*np.pi,24),[z0,z1]);xx=cx+rad*np.cos(aa);yy=cy+rad*np.sin(aa);ax.plot_surface(xx,yy,zz,color='#8b6545',alpha=.5);extra_bounds.extend(np.stack([xx,yy,zz],axis=-1).reshape(-1,3))
 if '山顶交付区' in env:
  pad=env['山顶交付区'];cx,cy=pad['中心XY_米'];sx,sy=np.asarray(pad['尺寸XY_米'])/2;z=pad['地面高度_米']+.04
  ax.add_collection3d(Poly3DCollection([[(cx-sx,cy-sy,z),(cx+sx,cy-sy,z),(cx+sx,cy+sy,z),(cx-sx,cy+sy,z)]],facecolor='#ddbd42',alpha=.9))
 ax.plot(*r.T,'--',label='箱体参考');ax.plot(*p.T,label='箱体实际');ax.scatter(*p[0],label='起点');ax.scatter(*p[-1],label='记录终点')
 ax.set(xlabel='X（米）',ylabel='Y（米）',zlabel='相对起点Z（米）');ax.legend()
 bounds=np.vstack([p,r,np.asarray(env['障碍包围盒_米']).reshape(-1,3),np.asarray(extra_bounds).reshape(-1,3)])
 lo,hi=bounds.min(axis=0),bounds.max(axis=0);pad=np.maximum((hi-lo)*.05,1.)
 ax.set_xlim(lo[0]-pad[0],hi[0]+pad[0]);ax.set_ylim(lo[1]-pad[1],hi[1]+pad[1]);ax.set_zlim(lo[2]-pad[2],hi[2]+pad[2])
 if hasattr(ax,'set_box_aspect'):ax.set_box_aspect(hi-lo+2*pad)
 save(fig,'山地01_三维路线与圆柱.png' if mountain else '廊道01_三维路线与障碍.png','研究山地与圆柱中的连续运输' if mountain else '已知地图中的升降与绕障','灰色为配置的静态障碍包围盒，曲线是箱体质心；编队另作保守包络检查，曲线不穿障碍并不独立证明安全。')
 from core_charts import columns
 f=columns(Path(folder)/'廊道扰动与几何检查.csv') if (Path(folder)/'廊道扰动与几何检查.csv').exists() else {}
 if f:
  tf=f['任务时间_秒'];fig,axs=plt.subplots(3,1,figsize=(10,8),sharex=True)
  axs[0].plot(t,p[:,2],label='实际');axs[0].plot(t,r[:,2],'--',label='参考');axs[0].set_ylabel('相对高度（米）');axs[0].legend()
  for a in 'XYZ':
   axs[1].plot(tf,f['外力世界系'+a+'_牛'],label=a)
   axs[2].plot(tf,f['外力矩机体系'+a+'_牛米'],label=a)
  axs[1].set_ylabel('已施加外力（牛）');axs[2].set_ylabel('已施加外力矩（牛·米）');axs[2].set_xlabel('任务时间（秒）')
  for ax in axs:ax.grid(alpha=.25);ax.legend()
  save(fig,'山地02_升降与空间扰动.png' if mountain else '廊道02_升降与空间扰动.png','确认升降过程及廊道扰动实际触发','外力和力矩是对象收到的已知实验注入值，仅用于离线分析，不是控制器直接读取的真值，也不是实测风场。')

 if mountain and (Path(folder)/'控制误差诊断.csv').exists():
  diag=columns(Path(folder)/'控制误差诊断.csv');rope=columns(Path(folder)/'绳索几何状态.csv')
  fig,axs=plt.subplots(3,1,figsize=(10,8),sharex=True)
  for i,ax in enumerate(axs,1):
   if diag and rope and '无人机%d期望绳向Z'%i in diag:
    desired=np.degrees(np.arccos(np.clip(-diag['无人机%d期望绳向Z'%i],-1,1)))
    ax.plot(rope['任务时间_秒'],rope['绳索%d偏离竖直角_度'%i],label='实际张开角')
    ax.plot(diag['任务时间_秒'],desired,'--',label='期望方向对应角')
    ax.plot(diag['任务时间_秒'],diag['无人机%d绳向误差_度'%i],':',label='实际与期望方向夹角')
   ax.set_ylabel('绳索%d（度）'%i);ax.grid(alpha=.25);ax.legend()
  axs[-1].set_xlabel('任务时间（秒）')
  save(fig,'山地03_张开角与绳向跟踪.png','允许斜绳  评价方向跟踪而非趋近竖直','张开角非零是正常队形；方向误差才表示偏离控制目标。参考取自当次控制器日志，不用固定25度代替实际参考。')
