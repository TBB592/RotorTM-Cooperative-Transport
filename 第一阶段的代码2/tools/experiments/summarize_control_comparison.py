"""Rebuild tables and plots exclusively from saved experiment records."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import json,csv
from pathlib import Path
from literature_basis import BASE


def main():
    from upstream_analysis import analyze
    root=group_path(BASE.parent/'数据','控制算法对照');records=[]
    for folder in sorted(root.glob('第*次_*')):
        a=folder/'结果摘要.json';b=folder/'初始参数与来源.json'
        if not a.exists() or not b.exists():continue
        r=json.loads(a.read_text(encoding='utf-8'));c=json.loads(b.read_text(encoding='utf-8'))
        record={'文件夹':folder.name,'控制器':c['控制器'],'条件':c['非理想条件'],'任务':c['任务']['类型'],'种子':c['随机种子'],
                '积分步_秒':c['物理积分步_秒'],'RMSE_米':r.get('位置RMSE_米'),'最大误差_米':r.get('最大位置误差_米'),
                '末段误差_米':r.get('末段位置误差_米'),'异常':r.get('异常')}
        records.append(record)
        if r.get('样本数',0)>1 and not (folder/'图表解读.md').exists():
            try:analyze(folder)
            except Exception as exc:(folder/'图片生成失败.txt').write_text(repr(exc),encoding='utf-8')
    (root/'完整对照索引.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')
    with (root/'算法与非理想工况对照表.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(records[0]));writer.writeheader();writer.writerows(records)
    lines=['# 实际控制对照结果','','此表来自保存的真实运行。无统计重复的单次实验不能证明普适性；平动MPC不是全系统NMPC。不同任务不得直接排名。','','|控制器|条件|任务|种子|RMSE(m)|末段误差(m)|状态|','|---|---|---|---:|---:|---:|---|']
    for r in records:
        lines.append('|%s|%s|%s|%s|%s|%s|%s|'%(r['控制器'],r['条件'],r['任务'],r['种子'],r['RMSE_米'],r['末段误差_米'],'失败：'+str(r['异常']) if r['异常'] else '完成，尚非真机认证'))
    lines+=['','全通道延迟sensor_delay与保留本地IMU的local_imu_delay是不同测试；失败记录不删除。','各次完整参数、中文采样数据及曲线位于对应编号目录。']
    (root/'算法对照总表.md').write_text('\n'.join(lines),encoding='utf-8')
    print(root/'算法对照总表.md')


if __name__=='__main__':main()
