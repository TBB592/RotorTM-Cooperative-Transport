"""One-time, journalled cleanup. Never touches installed software or flight code."""
from pathlib import Path
import hashlib,json,shutil,collections

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'整理交付_20261104'
assert ROOT.name=='空中合力' and (ROOT/'第一阶段的代码2/synchronous_transport.py').is_file()
records=[]
def safe(p):
    p=Path(p).resolve()
    if not p.is_relative_to(ROOT) or p==ROOT:raise RuntimeError(str(p))
    return p
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def remove(p,why,replacement=''):
    p=safe(p)
    if not p.is_file():return
    records.append({'操作':'删除','路径':str(p.relative_to(ROOT)),'字节':p.stat().st_size,'SHA256':digest(p),'原因':why,'保留替代':replacement})
    # Journal is persisted before each deletion.
    (OUT/'清理明细.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')
    p.unlink()
def move(p,d,why):
    p=safe(p);d=safe(d)
    if not p.exists():return
    if d.exists():raise RuntimeError('目标已存在：'+str(d))
    d.parent.mkdir(parents=True,exist_ok=True)
    shutil.move(str(p),str(d))
    records.append({'操作':'移动','路径':str(p.relative_to(ROOT)),'新路径':str(d.relative_to(ROOT)),'原因':why})
    (OUT/'清理明细.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')

before=[p for p in ROOT.rglob('*') if p.is_file()]
before_bytes=sum(p.stat().st_size for p in before)
protected=ROOT/'数据/同步交互运输/第0001次_2026年11月02日_18时02分49秒/中文采样数据.csv'
protected_hash=digest(protected)
code_hash={str(p.relative_to(ROOT)):digest(p) for name in ['第一阶段的代码1','第一阶段的代码2'] for p in (ROOT/name).rglob('*') if p.is_file() and '__pycache__' not in p.parts}
(OUT/'整理前源码哈希.json').write_text(json.dumps(code_hash,ensure_ascii=False,indent=2),encoding='utf-8')

for p in list(ROOT.rglob('*')):
    if not p.is_file():continue
    if '__pycache__' in p.parts or p.suffix in ['.pyc','.pyo']:
        remove(p,'可重新生成的Python缓存')
    elif p.is_relative_to(ROOT/'报告') and ('编译临时文件' in p.parts or p.suffix in ['.aux','.log','.out','.toc','.fls','.fdb_latexmk'] or p.name.endswith('.synctex.gz')):
        remove(p,'LaTeX编译副产物；保留tex、PDF和插图')

latest=protected.parent
for p in list((ROOT/'数据').rglob('*')):
    if not p.is_file() or p.is_relative_to(latest):continue
    if p.name.endswith('.bag.active'):
        remove(p,'旧版中断运行未封装消息包；保留同目录说明和其他记录')
    elif p.suffix=='.bag' and (p.parent/'中文采样数据.csv').is_file() and (p.parent/'数据分析.json').is_file():
        remove(p,'已停用运行的大型话题包；保留采样、参数、分析及图表',str(p.parent.relative_to(ROOT))+'/中文采样数据.csv + 数据分析.json')

# Only root duplicate PDFs are removed; classified source and download records stay.
for p in list((ROOT/'参考文献').glob('*.pdf')):
    candidates=[f for f in (ROOT/'参考文献').rglob('*.pdf') if f.parent!=p.parent and f.stat().st_size==p.stat().st_size]
    same=next((f for f in candidates if digest(f)==digest(p)),None)
    if same:remove(p,'与分类目录论文逐字节相同',str(same.relative_to(ROOT)))

# Obsolete export is not a development checkout. Preserve any unique contents.
old=ROOT/'GitHub上传版本'
if old.exists():
    lookup={}
    for p in ROOT.rglob('*'):
        if p.is_file() and not p.is_relative_to(old) and not p.is_relative_to(OUT):lookup.setdefault((p.stat().st_size,digest(p)),str(p.relative_to(ROOT)))
    for p in list(old.rglob('*')):
        if not p.is_file():continue
        replacement=lookup.get((p.stat().st_size,digest(p)))
        if replacement:remove(p,'旧上传副本；其他目录保留相同内容',replacement)
        else:move(p,ROOT/'代码归档/旧上传版本独有文件'/p.relative_to(old),'旧上传副本独有内容，保留归档而非误删')

# Move complete experiment folders intact, including failures and raw CSVs.
historical=['第一阶段补齐验证','飞控优化验证','文献模型基线','原始运行','运输飞控优化','运输速度验证','运行时序诊断','整理验证','资料驱动三机运输']
for name in historical:move(ROOT/'数据'/name,ROOT/'数据/历史实验'/name,'旧模型或诊断记录归入历史，当前主目录保留现行实验')
move(ROOT/'数据/初始参数.md',ROOT/'数据/历史实验/旧版初始参数_20261024.md','旧参数不再冒充当前代码2参数')

for p in sorted([p for p in ROOT.rglob('*') if p.is_dir()],key=lambda p:len(p.parts),reverse=True):
    if not any(p.iterdir()):safe(p).rmdir()
assert digest(protected)==protected_hash
for rel,h in code_hash.items():
    assert digest(ROOT/rel)==h,'源码被改变：'+rel
after=[p for p in ROOT.rglob('*') if p.is_file()]
summary={'删除文件数':sum(r['操作']=='删除' for r in records),'删除字节':sum(r.get('字节',0) for r in records),'移动条目数':sum(r['操作']=='移动' for r in records),'整理前文件数':len(before),'整理前总字节':before_bytes,'整理后文件数':len(after),'最新原始CSV_SHA256':protected_hash,'源码逐文件未改变':True}
(OUT/'整理结果.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
lines=['# 清理与保留说明','', '本次保留不同工况和失败记录；没有将实验结果改为成功。', '',f"删除 {summary['删除文件数']} 个文件，释放 {summary['删除字节']/1048576:.2f} MiB。代码1、代码2非缓存文件逐个哈希核验未改变。",'', '逐文件路径、哈希、删除依据与替代位置见清理明细.json。', '', '旧实验已移入 数据/历史实验；旧文档中引用这些目录时，应加上历史实验这一层。最新交互、算法对照、圆周运输及参数变化目录保持原位置。']
(OUT/'清理说明.md').write_text('\n'.join(lines),encoding='utf-8')
print(json.dumps(summary,ensure_ascii=False))
