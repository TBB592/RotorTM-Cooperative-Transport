import sys,json,hashlib
from pathlib import Path
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());sys.path.insert(0,str(R));import project_paths
from upstream_analysis import analyze
from simple_results import publish_safely
for p in sorted((R.parent/'数据/05_其他实验/山地张开运输验证_20261111').rglob('结果摘要.json')):
 f=p.parent;s=json.loads(p.read_text());
 if s.get('样本数',0)<2:continue
 old=hashlib.sha256((f/'中文采样数据.csv').read_bytes()).hexdigest();analyze(f);assert hashlib.sha256((f/'中文采样数据.csv').read_bytes()).hexdigest()==old;publish_safely(f)
 print(str(f.relative_to(R.parent/'数据')),len(json.loads((f/'核心图表清单.json').read_text())['图片']),flush=True)
