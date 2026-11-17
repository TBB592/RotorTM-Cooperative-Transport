"""Plot measured/target tension and correction separately for every UAV."""
import sys,json
from pathlib import Path
import numpy as np
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());sys.path.insert(0,str(R));import project_paths
from core_charts import columns
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
font=next((p for p in [Path('C:/Windows/Fonts/msyh.ttc'),Path('/mnt/c/Windows/Fonts/msyh.ttc')] if p.exists()),None)
fp=FontProperties(fname=str(font)) if font else None
def plot(folder):
 folder=Path(folder);f=folder/'受力反馈修正.csv'
 if not f.exists():return
 cfg=json.loads((folder/'初始参数与来源.json').read_text(encoding='utf-8')) if (folder/'初始参数与来源.json').exists() else {}
 offset=cfg.get('等待物理时间_秒',2.)
 c=columns(f);t=c['物理时间_秒']-offset
 fig,axes=plt.subplots(3,2,figsize=(12,8),sharex=True)
 for i in range(1,4):
  ax=axes[i-1,0];ax.plot(t,c[f'吊点{i}目标投影拉力_牛'],label='目标');ax.plot(t,c[f'吊点{i}测量投影拉力_牛'],ls='--',label='模拟测量');ax.set_ylabel(f'{i}号绳拉力（牛）',fontproperties=fp);ax.legend(prop=fp)
  ax=axes[i-1,1];ax.plot(t,c[f'吊点{i}拉力修正_牛']);ax.set_ylabel(f'{i}号修正（牛）',fontproperties=fp)
 for ax in axes.ravel():ax.grid(alpha=.25)
 for ax in axes[-1]:ax.set_xlabel('任务时间（秒，负值为预热）',fontproperties=fp)
 left=np.concatenate([c[f'吊点{i}{k}投影拉力_牛'] for i in range(1,4) for k in ['目标','测量']]);lo,hi=np.nanmin(left),np.nanmax(left);pad=max((hi-lo)*.05,1.)
 right=max(float(np.nanmax(abs(c[f'吊点{i}拉力修正_牛']))) for i in range(1,4));right=max(right*1.05,.1)
 for ax in axes[:,0]:ax.set_ylim(lo-pad,hi+pad)
 for ax in axes[:,1]:ax.set_ylim(-right,right)
 fig.suptitle('测力反馈：三机统一刻度，左列纵轴局部放大；仿真测量，非硬件实测',fontproperties=fp);fig.tight_layout();fig.savefig(str(folder/'挂点测力闭环_三机分图.png'),dpi=150);plt.close(fig)
 # Add to the declared core-chart list rather than hide it among old diagnostics.
 for index in folder.glob('*核心*json'):
  try:
   v=json.loads(index.read_text(encoding='utf-8'))
   if isinstance(v,dict) and isinstance(v.get('图片'),list):v['图片']=list(dict.fromkeys(v['图片']+['挂点测力闭环_三机分图.png']));index.write_text(json.dumps(v,ensure_ascii=False,indent=2),encoding='utf-8')
  except (ValueError,UnicodeError):pass
 (folder/'挂点测力图说明.md').write_text('三机左列统一纵轴且局部放大，右列统一对称纵轴。左列：目标和模拟测得的实际方向投影拉力，用于判断受力是否跟踪；右列：控制器额外施加的有界拉力修正，用于检查是否持续顶到限幅。三行分别对应三架无人机，避免遮盖。曲线单位均为牛；不是无人机总推力。任务时间按参数快照的等待物理时间换算，离线默认为2秒预热；不能将差值直接解释为传感器测量误差。',encoding='utf-8')
 from simple_results import publish_safely
 publish_safely(folder)
if __name__=='__main__':plot(sys.argv[1])
