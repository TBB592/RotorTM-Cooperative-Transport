"""Download public primary sources; preserve URLs, hashes and exact revisions."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
from pathlib import Path
import urllib.request,json,hashlib,time,concurrent.futures,zipfile,io
ROOT=PROJECT_ROOT.parent
REF=ROOT/'参考文献'/'分类调研_20261031'
REF.mkdir(parents=True,exist_ok=True)
ITEMS=[
 ('01_模型与仿真','RotorTM_2205.05140.pdf','https://arxiv.org/pdf/2205.05140'),
 ('02_协同控制','Lee_2014_多机刚性载荷几何控制.pdf','https://arxiv.org/pdf/1403.3684'),
 ('02_协同控制','Li_Loianno_2023_多机载荷NMPC.pdf','https://arxiv.org/pdf/2303.06165'),
 ('03_柔性绳索对照','Goodarzi_2015_多机柔性绳索动力学.pdf','https://arxiv.org/pdf/1501.04910'),
 ('03_柔性绳索对照','Goodarzi_2015_多机柔性绳索稳定控制.pdf','https://arxiv.org/pdf/1511.02180'),
 ('04_规划与算法选型','MPC综述_2011.11104.pdf','https://arxiv.org/pdf/2011.11104'),
 ('05_机型与开源参数','Holybro_X500_V2_官方产品页.html','https://holybro.com/products/px4-development-kit-x500-v2'),
 ('05_机型与开源参数','PX4_x500_电机模型.sdf','https://raw.githubusercontent.com/PX4/PX4-gazebo-models/main/models/x500/model.sdf'),
 ('05_机型与开源参数','PX4_x500_base_刚体与几何.sdf','https://raw.githubusercontent.com/PX4/PX4-gazebo-models/main/models/x500_base/model.sdf'),
 ('06_任务与物品','Pelican_1200_官方产品页.html','https://www.pelican.com/us/en/product/cases/protector/1200'),
]
def fetch(url):
 req=urllib.request.Request(url,headers={'User-Agent':'Mozilla/5.0 research-reference-archive'})
 with urllib.request.urlopen(req,timeout=90) as r:return r.read()
def one(item):
 cat,name,url=item;dst=REF/cat/name;dst.parent.mkdir(parents=True,exist_ok=True)
 try:
  if dst.exists() and dst.stat().st_size>100:raw=dst.read_bytes()
  else:
   raw=fetch(url)
   if name.endswith('.pdf') and not raw.startswith(b'%PDF'):raise ValueError('not a PDF')
   dst.write_bytes(raw)
  return {'分类':cat,'文件':str(dst.relative_to(REF)),'来源':url,'状态':'已下载','字节数':len(raw),'SHA256':hashlib.sha256(raw).hexdigest()}
 except Exception as e:return {'分类':cat,'文件':name,'来源':url,'状态':'未下载','原因':str(e)}
with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:results=list(pool.map(one,ITEMS))
# Pin the official release branch; do not overwrite the working ROS workspace.
try:
 meta=json.loads(fetch('https://api.github.com/repos/arplaboratory/RotorTM/commits/Python%2FROS'))
 sha=meta['sha']; archive=REF/'01_模型与仿真'/('RotorTM_原版_'+sha[:12]+'.zip')
 if not archive.exists():archive.write_bytes(fetch('https://codeload.github.com/arplaboratory/RotorTM/zip/'+sha))
 dest=PROJECT_ROOT/'开源基线'/('RotorTM_'+sha[:12]);dest.mkdir(parents=True,exist_ok=True)
 with zipfile.ZipFile(archive) as z:
  prefix=z.namelist()[0]
  for name in z.namelist():
   rel=name[len(prefix):]
   if not rel or '..' in Path(rel).parts:continue
   p=dest/rel
   if name.endswith('/'):p.mkdir(parents=True,exist_ok=True)
   else:p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes(z.read(name))
 results.append({'分类':'01_模型与仿真','来源':'https://github.com/arplaboratory/RotorTM/tree/'+sha,'提交':sha,'状态':'已下载','源码位置':str(dest),'SHA256':hashlib.sha256(archive.read_bytes()).hexdigest()})
except Exception as e:results.append({'来源':'RotorTM上游源码','状态':'未下载','原因':str(e)})
(REF/'来源与下载记录.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
for r in results:print(r.get('文件',r.get('来源')),r['状态'],r.get('原因',''),flush=True)
