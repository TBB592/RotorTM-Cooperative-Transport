from pathlib import Path
import sys,json,shutil,hashlib
R=Path('F:/空中合力/Git工作副本');C=R/'第一阶段的代码2';sys.path.insert(0,str(C));import project_paths
from upstream_analysis import analyze
from core_charts import columns,nmpc_statistics
from simple_results import publish_run
O=R/'报告/飞控实现与逐图分析_20261111';O.mkdir(parents=True,exist_ok=True);assets=O/'图表';assets.mkdir(exist_ok=True)
G=R/'数据/01_箱体研究/箱体NMPC改进验证_20261110'
main=G/'第0002次_2026年11月10日_11时36分13秒'
def read(p):return json.loads(p.read_text(encoding='utf-8-sig')) if p.exists() else None
cases={}
for label,folder in [('主实验理想两圈',main),('改进后未知增重',G/'第0001次_2026年11月10日_11时33分14秒'),('噪声时延初次',G/'第0003次_2026年11月10日_11时39分09秒'),('噪声时延修正后',G/'第0004次_2026年11月10日_11时43分05秒'),('最终理想单圈',G/'第0005次_2026年11月10日_11时44分17秒'),('改进前未知增重',R/'数据/01_箱体研究/箱体NMPC实际应用_20261110/第0003次_2026年11月10日_11时17分30秒'),('改进前理想两圈',R/'数据/01_箱体研究/箱体NMPC实际应用_20261110/第0002次_2026年11月10日_11时11分29秒')]:
    if not folder.exists():continue
    cases[label]={'目录':str(folder),'结果':read(folder/'结果摘要.json'),'验收':read(folder/'运输验收.json'),'参数':read(folder/'初始参数与来源.json'),'NMPC统计':nmpc_statistics(folder),'原始CSV_SHA256':hashlib.sha256((folder/'中文采样数据.csv').read_bytes()).hexdigest()}
charts=read(main/'核心图表清单.json')
for name in charts['图片']:shutil.copy2(main/name,assets/name)
for name in ['逐图分析.json','单机图表数值摘要.json']:shutil.copy2(main/name,O/name)
mapping=read(R/'数据/.实验目录映射.json');display=mapping['实验'][main.relative_to(R/'数据').as_posix()]['展示目录']
data={'主目录':str(main),'简洁目录':str(R/'数据'/display),'日期':'2026-11-11','实际控制设置':read(C/'参数设置/当前控制实验.json'),'实际NMPC设置':read(C/'参数设置/NMPC设置.json'),'案例':cases,'图表清单':charts,
      '单机摘要':read(main/'单机图表数值摘要.json'),'逐图分析':read(main/'逐图分析.json'),'源码SHA256':{n:hashlib.sha256((C/n).read_bytes()).hexdigest() for n in ['src/control/coupled_nmpc.py','src/control/coupled_prediction.py','src/control/nmpc_policy.py','src/control/disturbance_observer.py','synchronous_transport.py','src/physics/native_propagation.py']}}
(O/'报告证据与数值.json').write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf-8')
# Put a direct link in each published explanation without changing raw samples.
pub=publish_run(main)
print(json.dumps({'报告目录':str(O),'主实验图数':len(charts['图片']),'主实验展示路径':str(pub),'案例数':len(cases)},ensure_ascii=False))
