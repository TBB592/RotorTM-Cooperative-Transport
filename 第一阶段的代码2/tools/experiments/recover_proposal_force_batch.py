import sys,json
from pathlib import Path
from recover_native_forces import recover
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());G=R.parent/'数据/05_其他实验/开题对照_随机圆柱_物理外力校正_20261114';D=R.parent/'报告/开题对照与自查_20261114/修正外力接口批次';records=[]
for f in sorted(G.rglob('结果摘要.json')):
 p=f.parent;out=p/'挂点受力核查.json';v=json.loads(out.read_text(encoding='utf-8')) if out.exists() else recover(p);records.append({'目录':str(p),**v});print(json.dumps(records[-1],ensure_ascii=False),flush=True)
(D/'挂点受力与物理平衡核查汇总.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')
