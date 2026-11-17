import sys,json,csv
from pathlib import Path
import numpy as np
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());D=R.parent/'报告/验证推进_20261114/时间步验证';D.mkdir(exist_ok=True)
G=R.parent/'数据/05_其他实验';files=list((G/'时间步验证_20261114').rglob('结果摘要.json'))+list((G/'山地配对验证_20261114/spread_integral_ideal_seed0').rglob('结果摘要.json'))
items=[]
for f in files:
 c=json.loads((f.parent/'初始参数与来源.json').read_text(encoding='utf-8'));v=json.loads(f.read_text(encoding='utf-8'))
 with (f.parent/'中文采样数据.csv').open(encoding='utf-8-sig') as h:rows=list(csv.DictReader(h))
 t=np.array([float(a['任务时间_秒']) for a in rows]);p=np.array([[float(a['载荷实际'+k+'_米']) for k in 'XYZ'] for a in rows]);items.append((c['物理积分步_秒'],t,p,v,f.parent))
items.sort(key=lambda z:z[0]);fine=items[0];out=[]
for dt,t,p,v,folder in items:
 mask=(t>=fine[1][0])&(t<=fine[1][-1]);q=np.column_stack([np.interp(t[mask],fine[1],fine[2][:,k]) for k in range(3)])
 out.append({'物理步_秒':dt,'控制周期_秒':.01,'RMSE_米':v['位置RMSE_米'],'相对最细步的采样位置最大差_米':float(np.linalg.norm(p[mask]-q,axis=1).max()),'最大绳长残差_米':v['最大绳长残差_米'],'异常':v['异常'],'目录':str(folder)})
(D/'时间步对照.json').write_text(json.dumps(out,ensure_ascii=False,indent=2),encoding='utf-8')
s='# 时间步敏感性检查\n\n控制周期保持0.01秒，改变外层物理推进步；原生RK23内部仍自适应。比较同一参考和同一对象，不能用这个实验认定积分阶数或真机准确度。\n\n|物理步/s|位置RMSE/m|与最细步采样位置最大差/m|绳长残差/m|\n|---:|---:|---:|---:|\n'
for v in out:s+='|%.4f|%.10g|%.6g|%.6g|\n'%(v['物理步_秒'],v['RMSE_米'],v['相对最细步的采样位置最大差_米'],v['最大绳长残差_米'])
s+='\n差异由保存采样点计算，最细步结果只是本次比较参照，并非真实轨迹。\n';(D/'时间步对照.md').write_text(s,encoding='utf-8');print(json.dumps(out,ensure_ascii=False))
