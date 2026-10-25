"""Repair copied closed bags only; never modify the original .active evidence."""
import sys,json,shutil,subprocess,hashlib,os
from pathlib import Path
folder=Path(sys.argv[1]).resolve();records=[]
for active in folder.glob('*/原始消息/**/*.bag.active'):
 case=next((p for p in active.parents if (p/'配置与运行状态.json').exists()),None)
 if case is None:raise RuntimeError('No finished trial metadata: '+str(active))
 meta=json.loads((case/'配置与运行状态.json').read_text(encoding='utf-8'))
 if not meta.get('status'):raise RuntimeError('Trial completion status missing')
 # Check recorder descendants too: roslaunch exit alone does not imply bag closure.
 for d in Path('/proc').iterdir():
  if not d.name.isdigit():continue
  try:args=[v.decode('utf-8') for v in (d/'cmdline').read_bytes().split(bytes([0])) if v]
  except (OSError,UnicodeError):continue
  if args and args[0]=='/opt/ros/noetic/lib/rosbag/record' and '-O' in args and str(Path(args[args.index('-O')+1]).resolve())+'.active'==str(active.resolve()):raise RuntimeError('Recorder still running; stop it before copying: '+str(active))
 copy=active.with_name('原始消息_重建索引.bag')
 if copy.exists():
  before=copy.with_name(copy.stem+'.orig.bag')
  same=before.exists() and hashlib.sha256(before.read_bytes()).digest()==hashlib.sha256(active.read_bytes()).digest()
  records.append({'原始文件':str(active.relative_to(folder)),'恢复副本':str(copy.relative_to(folder)),'原始文件与重建前副本相同':same,'操作':'复核已有索引重建副本，原文件保留'})
  if not same:raise RuntimeError('Earlier repair was a live snapshot; do not use it as complete evidence')
  continue
 old=hashlib.sha256(active.read_bytes()).hexdigest();shutil.copy2(active,copy)
 result=subprocess.run(['rosbag','reindex',str(copy)],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
 (active.parent/'重建索引.log').write_text(result.stdout,encoding='utf-8')
 if result.returncode:raise RuntimeError(result.stdout)
 if hashlib.sha256(active.read_bytes()).hexdigest()!=old:raise RuntimeError('Original file changed')
 records.append({'原始文件':str(active.relative_to(folder)),'原始文件SHA256':old,'恢复副本':str(copy.relative_to(folder)),'操作':'从关闭的active原文件复制后重建ROS索引；原文件保留','原文件未改变':True})
(folder/'索引恢复记录.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8');print('reindexed',len(records))
