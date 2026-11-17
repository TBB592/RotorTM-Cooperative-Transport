import sys,json
from pathlib import Path
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());sys.path.insert(0,str(R));import project_paths
from transport_acceptance import assess
records=json.loads((R.parent/'报告/验证推进_20261114/本轮12次实验索引.json').read_text(encoding='utf-8'));out=[]
for v in records:
 f=Path(v['目录']);a=assess(f);out.append({'目录':str(f),'记录完整性通过':a['记录完整性通过'],'终点条件通过':a['终点条件通过'],'物理外力证据':'历史直接注入，不能作为严格物理抗扰证据'})
(R.parent/'报告/开题对照与自查_20261114/旧12次记录完整性复核.json').write_text(json.dumps(out,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(out,ensure_ascii=False))
