"""Sequential research experiments; no fabricated pass or automatic certification."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
from pathlib import Path
import argparse,json,subprocess,sys
BASE=PROJECT_ROOT

def screening(result,analysis,task):
    reasons=[]
    if result.get('异常') or not result.get('是否完成预定观察'):reasons.append('运行异常或观察未完成')
    if not result.get('原版模型未修改'):reasons.append('上游校验未通过')
    if not result.get('记录质量',{}).get('记录完整性通过'):reasons.append('记录质量未通过')
    if task.get('参考峰值速度_米每秒',0)<.95*task.get('请求峰值速度_米每秒',1):reasons.append('参考速度未达到请求值的95%，不能算该请求速度验证')
    thrust=analysis.get('各机推力能力筛查',{})
    if not thrust:reasons.append('缺少推力能力筛查')
    if any(v.get('超名义上限采样数',0)>0 for v in thrust.values()):reasons.append('推力指令超过名义能力')
    return {'允许继续更高速':not reasons,'原因':'；'.join(reasons) if reasons else '基础运行与名义推力筛查通过；仍需人工分析跟踪、姿态、摆动和真实能力，非稳定性或实机认证'}

def write_run_summary(folder):
    folder=Path(folder)
    result=json.loads((folder/'结果摘要.json').read_text(encoding='utf-8'))
    config=json.loads((folder/'初始参数与来源.json').read_text(encoding='utf-8'))
    a=folder/'数据分析.json';analysis=json.loads(a.read_text(encoding='utf-8')) if a.exists() else {}
    task=config['任务参数'];gate=screening(result,analysis,task)
    summary={'运行结果':result,'任务参数':task,'分级筛查':gate}
    (folder/'速度实验摘要.md').write_text('# 本次运输速度实验\n\n以下为真实运行结果和任务设定的分开记录。基础筛查不等于算法或实际飞机已经可靠。\n\n```json\n'+json.dumps(summary,ensure_ascii=False,indent=2)+'\n```\n\n各机状态、载荷与绳索几何图的意义见图表解读.md。',encoding='utf-8')
    return gate

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--speeds',type=float,nargs='+',default=[.5,1,2,3,5,10]);ap.add_argument('--repeats',type=int,default=3);ap.add_argument('--scaled',action='store_true',help='按速度平方扩大道路尺度；不与固定路线误差直接排名');args=ap.parse_args()
    if args.repeats<1 or any(v not in [.5,1,2,3,5,10] for v in args.speeds):ap.error('次数至少1，速度只能取0.5/1/2/3/5/10')
    root=BASE.parent/'数据'/'运输速度验证';root.mkdir(parents=True,exist_ok=True)
    records=[]
    for speed in sorted(set(args.speeds)):
        for rep in range(1,args.repeats+1):
            before=set(root.iterdir());prefix='达速' if args.scaled else '速度'
            command=[sys.executable,str(source_file('run_literature_baseline.py')),'--profile',str(BASE/'参数设置/论文参考三机科研平台_代理参数/profile.json'),'--mission',str(BASE/'参数设置/运输任务'/('%s%g米每秒.json'%(prefix,speed))),'--port','11432']
            code=subprocess.run(command).returncode
            created=[d for d in set(root.iterdir())-before if d.is_dir()]
            if len(created)!=1:raise RuntimeError('没有唯一的新实验目录，拒绝猜测结果归属')
            folder=created[0];gate=write_run_summary(folder)
            records.append({'请求速度':speed,'组内第几次':rep,'文件夹':folder.name,'退出码':code,'筛查':gate})
            (root/'分级实验索引.md').write_text('# 分级实验索引\n\n同一速度重复多次；遇到异常、无数据、名义超推力或参考未达速，停止自动升速。不是完整安全验收。\n\n```json\n'+json.dumps(records,ensure_ascii=False,indent=2)+'\n```',encoding='utf-8')
            if code or not gate['允许继续更高速']:print('停止升速：',gate,flush=True);return 1
    return 0
if __name__=='__main__':sys.exit(main())
