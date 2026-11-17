import sys,csv
from pathlib import Path
import numpy as np
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());G=R.parent/'数据/05_其他实验/开题对照_随机圆柱_物理外力校正_20261114'
font=FontProperties(fname=str(next(p for p in [Path('C:/Windows/Fonts/msyh.ttc'),Path('/mnt/c/Windows/Fonts/msyh.ttc')] if p.is_file())))
for source in G.rglob('挂点受力离线重放.csv'):
 with source.open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
 t=np.array([float(v['任务时间_秒']) for v in rows]);fig,axes=plt.subplots(3,1,figsize=(10,7),sharex=True,sharey=True)
 for i,ax in enumerate(axes,1):ax.plot(t,[float(v['挂点%d沿绳拉力_牛'%i]) for v in rows]);ax.set_ylabel('挂点%d拉力（牛）'%i,fontproperties=font);ax.grid(alpha=.25)
 axes[-1].set_xlabel('任务时间（秒）',fontproperties=font);fig.suptitle('原生记录离线重放拉力 非硬件测量',fontproperties=font);fig.tight_layout();fig.savefig(source.parent/'挂点受力_三机分图.png',dpi=140);plt.close(fig)
print('受力图已按保存数据更新')
