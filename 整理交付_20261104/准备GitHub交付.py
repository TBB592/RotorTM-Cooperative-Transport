"""Prepare reviewable Git working copy; does not commit or push."""
from pathlib import Path
import shutil,json,hashlib,subprocess,re

P=Path(__file__).resolve().parents[1]
R=Path(r'C:\Users\lenovo\source\RotorTM-Cooperative-Transport')
assert (R/'.git').is_dir() and P.name=='空中合力'
def safe(p,base):
    if not p.resolve().is_relative_to(base.resolve()) or p.resolve()==base.resolve():raise ValueError(str(p))
def write(p,s):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(s,encoding='utf-8')
def copytree(src,dst,allowed=None):
    for f in src.rglob('*'):
        if not f.is_file() or any(x in f.parts for x in ['.git','__pycache__','.pytest_cache','编译临时文件']):continue
        if f.suffix in ['.pyc','.pyo','.bag','.aux','.log','.out','.toc'] or f.name.endswith('.bag.active'):continue
        if allowed and not allowed(f):continue
        target=dst/f.relative_to(src);safe(target,R);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(f,target)

# Remove obsolete root entry points only after full local versions were verified.
tracked=subprocess.check_output(['git','-C',str(R),'ls-files','-z']).decode('utf-8').split('\0')
for rel in tracked:
    if not rel:continue
    f=R/rel
    if rel.startswith('RotorTM-Python-ROS/') or ('/' not in rel and f.suffix in ['.py','.cmd','.sh','.ps1']):
        safe(f,R)
        if f.is_file():f.unlink()
for name in ['第一阶段的代码1','第一阶段的代码2','交接']:
    copytree(P/name,R/name)
for name in ['README.md','AGENTS.md']:
    shutil.copy2(P/name,R/name)
copytree(P/'报告',R/'报告',lambda f:'历史版本' not in f.parts and f.suffix in ['.md','.tex','.pdf','.png','.jpg','.jpeg','.docx','.bib'])

source_index=[]
for f in sorted((P/'参考文献').rglob('*')):
    if f.is_file() and f.suffix.lower() in ['.pdf','.md','.json']:
        source_index.append({'本机相对路径':f.relative_to(P).as_posix(),'字节':f.stat().st_size,'SHA256':hashlib.sha256(f.read_bytes()).hexdigest(),'全文随仓库上传':f.suffix.lower()!='.pdf'})
copytree(P/'参考文献',R/'参考文献',lambda f:f.suffix.lower() in ['.md','.json'])
write(P/'参考文献/资料文件索引.json',json.dumps(source_index,ensure_ascii=False,indent=2))
shutil.copy2(P/'参考文献/资料文件索引.json',R/'参考文献/资料文件索引.json')
reftext='# 参考文献与来源\n\n论文全文与下载资料保存在本机分类目录。仓库只提供研究说明、下载/来源记录和文件哈希，不重分发论文全文。资料文件索引.json列出本机文件名及SHA256；来源URL见分类调研目录的来源与下载记录等JSON/Markdown。\n\n核心入口：\n- RotorTM固定原版模型：https://github.com/arplaboratory/RotorTM\n- 全系统NMPC研究：https://arxiv.org/abs/2301.08545\n- 高速实机协同吊运研究：https://arxiv.org/abs/2501.18802\n\n文献提出的方法不等于已移植。当前采用与未实现内容见交接/项目交接.md。根目录同哈希重复论文已删除，保留分类目录原件；路径映射见整理清单。\n'
write(P/'参考文献/README.md',reftext);write(R/'参考文献/README.md',reftext)

latest='同步交互运输/第0001次_2026年11月02日_18时02分49秒'
copytree(P/'数据'/latest,R/'数据'/latest)
copytree(P/'数据/控制算法对照',R/'数据/控制算法对照')
copytree(P/'数据/路径规划验证',R/'数据/路径规划验证')
# Code1 successful representative, leaving all other legacy runs local.
circle=P/'数据/圆周运输/第0007次_2026年10月31日_21时40分03秒'
if circle.exists():copytree(circle,R/'数据/圆周运输'/circle.name)
datatext='''# 数据目录索引

当前研究数据：
- 同步交互运输：当前代码2完整两圈八字，含每机CSV、14张图和参数；完整bag仅本机。
- 控制算法对照：17次不同候选/条件，包含失败证据。相同种子重复运行也保留编号与元数据，不伪称独立随机试验。
- 路径规划验证：已知测试地图参考与结果，尚无在线未知障碍验证。
- 圆周运输：旧版代码1，物理模型不同；GitHub只附第0007次示例，本机保留全部。
- 参数变化实验：本机旧版参数对照，不等于当前代码2普适性证明，完整数据不上传。
- 历史实验：本机保存的旧模型、速度探索、时序诊断与补齐验证；原目录名不变，增加历史实验层。

最新参数以实验目录的初始参数与来源.json为准；编辑下一次参数见代码2/参数设置。旧版初始参数.md已改名移入历史实验，避免与当前配置混淆。

图表说明见各次图表解读.md和无人机数据与新增图说明.md。CSV中的实际状态、测量/估计和指令不能混为一谈。没有记录的单机参考或绳索拉力不能补造。

清理删除了有采样与结果可替代的旧bag，保留最新完整bag；失败CSV和不同工况结果未删除。详细删除和迁移清单在整理交付_20261104。
'''
write(P/'数据/README.md',datatext);write(R/'数据/README.md',datatext)
write(P/'交接/验证记录.md','''# 整理后验证记录

2026-11-04：Windows运行代码2现有45项unittest，43项通过、2项因需要ROS跳过；这2项随后在WSL真实ROS环境中单独补跑并通过。验证了原版悬停平衡、加推力后动力学响应与悬停积分不跟随注入参考。

代码1/代码2非缓存文件逐个SHA256核对未改变。最新中文采样数据.csv哈希保持991ad088c5589b9378fb464e745d4f3f239ae14f92840c5337b72cf98a438675。测试产生的缓存已再次清除。

本次没有重新飞完整交互任务，也没有重新验证所有历史工况；整理不产生新的性能结论。当前默认完整实验仍为2026-11-02的两圈八字。
''')
shutil.copy2(P/'交接/验证记录.md',R/'交接/验证记录.md')
copytree(P/'整理交付_20261104',R/'整理交付_20261104',lambda f:f.suffix in ['.md','.json'])
write(R/'.gitignore','''__pycache__/
*.py[cod]
.pytest_cache/
.venv/
venv/
build/
devel/
install/
*.bag
*.bag.active
*.log
*.aux
*.out
*.toc
*.synctex.gz
.env
.env.*
*.pem
*.key
*.mp4
交付包*.zip
''')

# Keep Git byte-identical to the supplied baseline and avoid platform filters.
subprocess.run(['git','-C',str(R),'config','core.autocrlf','false'],check=True)
write(R/'.gitattributes','''* -text
''')
files=[]
for f in R.rglob('*'):
    if not f.is_file() or '.git' in f.parts:continue
    safe(f,R)
    if f.name.startswith('.env') or f.suffix in ['.pem','.key','.bag'] or f.stat().st_size>50*1024*1024:raise RuntimeError('不应上传：'+str(f))
    if f.suffix in ['.py','.md','.json','.yaml','.yml','.sh','.cmd','.ps1']:
        data=f.read_text(encoding='utf-8',errors='ignore')
        if re.search(r'(?:ghp_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{30,}|-----BEGIN (?:RSA |OPENSSH )?PRIVATE KEY-----)',data):raise RuntimeError('凭据疑似内容：'+str(f))
    files.append({'路径':f.relative_to(R).as_posix(),'字节':f.stat().st_size,'SHA256':hashlib.sha256(f.read_bytes()).hexdigest()})
write(P/'整理交付_20261104/上传文件核查.json',json.dumps(files,ensure_ascii=False,indent=2))
print(json.dumps({'待上传文件':len(files),'总MiB':sum(f['字节'] for f in files)/1048576},ensure_ascii=False))
