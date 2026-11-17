"""Summarize complete recorded experiments; never invent missing runs."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
from pathlib import Path
import json,csv,sys
import numpy as np
from error_analysis import paired_summary,columns

BASE=PROJECT_ROOT;ROOT=group_path(BASE.parent/'数据','误差分析验证_20261105')

def main():
    records=json.loads((ROOT/'实验索引.json').read_text(encoding='utf-8'))
    planned=json.loads((ROOT/'预定实验矩阵.json').read_text(encoding='utf-8'))
    if len(records)!=len(planned['cases']):raise RuntimeError('预定实验尚未结束，不生成最终结论')
    def find(name,condition,seed=0,dt=.005):
        return next(r for r in records if r['case']['controller']==name and r['case']['condition']==condition and r['case']['seed']==seed and r['case'].get('dt',.005)==dt)
    def folder(r):return ROOT/r['folder'].split('/')[-1]
    def metric(r):return r['analysis']['全程位置']['时间加权RMSE_米']
    pairs=[(find('integral_filtered','local_imu_delay',s),find('composite_filtered','local_imu_delay',s)) for s in range(1,7)]
    if any(a.get('result',{}).get('异常') or b.get('result',{}).get('异常') or 'analysis' not in a or 'analysis' not in b for a,b in pairs):raise RuntimeError('有失败/缺失配对，需明确处理后统计')
    stats=paired_summary([metric(a) for a,b in pairs],[metric(b) for a,b in pairs])
    coarse=find('composite_filtered','mass_bias');fine=find('composite_filtered','mass_bias',dt=.0025)
    c,f=columns(folder(coarse)/'中文采样数据.csv'),columns(folder(fine)/'中文采样数据.csv')
    assert np.allclose(c['任务时间_秒'],f['任务时间_秒'],rtol=0,atol=1e-10)
    pc=np.column_stack([c['载荷实际%s_米'%a] for a in 'XYZ']);pf=np.column_stack([f['载荷实际%s_米'%a] for a in 'XYZ'])
    step={'粗步长_秒':.005,'细步长_秒':.0025,'共同采样时刻最大位置差_米':float(np.max(np.linalg.norm(pc-pf,axis=1))),
          '时间加权RMSE差_米':metric(fine)-metric(coarse),'说明':'只是一组工况的两步敏感性检查，不能估计收敛阶或严谨误差上界'}
    failures=[{'case':r['case'],'folder':r.get('folder'),'异常':r.get('result',{}).get('异常') or r.get('exception')} for r in records if r.get('exception') or r.get('result',{}).get('异常')]
    summary={'总次数':len(records),'失败记录':failures,'噪声配对':stats,'步长检查':step,
             '噪声基线平均RMSE_米':float(np.mean([metric(a) for a,b in pairs])),
             '噪声候选平均RMSE_米':float(np.mean([metric(b) for a,b in pairs])),
             '默认选择':'保留integral_filtered；composite_filtered仅作为可选研究候选，不按已知真实工况自动切换',
             '原因':'候选在理想和质量偏差中改善，但在预定六组噪声延迟配对中退化，未获得一致优势。'}
    rows=[]
    for r in records:
        result=r.get('result',{});a=r.get('analysis',{});case=r['case']
        rows.append({'实验文件夹':r.get('folder','').split('/')[-1],'控制器':case['controller'],'工况':case['condition'],'种子':case['seed'],'物理步长_秒':case.get('dt',.005),
                     '异常':result.get('异常') or r.get('exception',''),'时间加权位置RMSE_米':a.get('全程位置',{}).get('时间加权RMSE_米'),
                     '采样最大位置误差_米':result.get('最大位置误差_米'),'末段三秒RMSE_米':a.get('末段三秒位置',{}).get('时间加权RMSE_米'),
                     '偏差向量模_米':a.get('全程位置',{}).get('偏差向量模_米'),'去均值波动RMS_米':a.get('全程位置',{}).get('去均值波动RMS_米'),
                     '载荷倾角峰值_度':result.get('载荷倾角峰值_度'),'绳长残差峰值_米':result.get('最大绳长残差_米'),'总推力裁剪次数':result.get('总推力裁剪次数')})
    with (ROOT/'全部实验结果.csv').open('w',encoding='utf-8-sig',newline='') as out:
        writer=csv.DictWriter(out,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    (ROOT/'本轮结论.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    font=next(p for p in [Path('C:/Windows/Fonts/msyh.ttc'),Path('/mnt/c/Windows/Fonts/msyh.ttc')] if p.exists())
    if hasattr(font_manager.fontManager,'addfont'):font_manager.fontManager.addfont(str(font))
    else:font_manager.fontManager.ttflist.extend(font_manager.createFontList([str(font)]))
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=str(font)).get_name(),'axes.unicode_minus':False})
    fig,axs=plt.subplots(1,3,figsize=(12,4.2))
    for ax,condition,label in zip(axs,['ideal','mass_bias','local_imu_delay'],['理想','质量增加15%','噪声＋通信延迟']):
        if condition=='local_imu_delay':
            a=np.array([metric(a) for a,b in pairs])*1000;b=np.array([metric(b) for a,b in pairs])*1000
            vals=[a.mean(),b.mean()];sd=[a.std(ddof=1),b.std(ddof=1)]
        else:vals=[metric(find(n,condition))*1000 for n in ['integral_filtered','composite_filtered']];sd=[0,0]
        ax.bar(['现有积分','复合候选'],vals,yerr=sd,color=['#28679a','#d07839'],capsize=4)
        ax.set_ylabel('时间加权RMSE（毫米）');ax.set_title(label);ax.grid(axis='y',alpha=.2)
    fig.suptitle('各子图纵轴不同；噪声误差棒为6次样本标准差，其余为确定性实验')
    fig.tight_layout();fig.savefig(ROOT/'对照01_分工况位置误差.png',dpi=170);plt.close(fig)
    fig,axs=plt.subplots(2,1,figsize=(10,7))
    for name,label in [('integral_filtered','现有积分'),('composite_filtered','复合候选')]:
        r=find(name,'mass_bias');d=columns(folder(r)/'中文采样数据.csv');g=columns(folder(r)/'控制误差诊断.csv')
        axs[0].plot(d['任务时间_秒'],1000*(d['载荷实际Z_米']-d['载荷参考Z_米']),label=label)
        axs[1].plot(g['任务时间_秒'],g['积分补偿Z_米每二次方秒'],label=label)
    axs[0].set_ylabel('高度误差（毫米）');axs[0].set_title('质量失配：真实高度减参考，负值为低于参考')
    axs[1].set_ylabel('补偿（米/秒²）');axs[1].set_xlabel('任务时间（秒）');axs[1].set_title('补偿由反馈误差积分得到，没有读取真实质量')
    for ax in axs:ax.legend();ax.grid(alpha=.2)
    fig.tight_layout();fig.savefig(ROOT/'对照02_质量偏差与补偿过程.png',dpi=170);plt.close(fig)
    fig,axs=plt.subplots(2,1,figsize=(10,7));seeds=np.arange(1,7)
    axs[0].plot(seeds,[1000*metric(a) for a,b in pairs],'o-',label='现有积分')
    axs[0].plot(seeds,[1000*metric(b) for a,b in pairs],'s-',label='复合候选');axs[0].legend();axs[0].set_ylabel('RMSE（毫米）')
    d=np.array(stats['每对差值'])*1000
    axs[1].bar(seeds,d,color='#bd613c');axs[1].axhline(0,color='k',lw=.8);axs[1].set_ylabel('候选减现有（毫米）');axs[1].set_xlabel('独立噪声种子')
    lo,hi=np.array(stats['差值95%t区间'])*1000
    axs[1].set_title('正值为候选更差；均值差%.3fmm，近似95%%t区间[%.3f, %.3f]mm'%(d.mean(),lo,hi))
    fig.tight_layout();fig.savefig(ROOT/'对照03_六组配对结果.png',dpi=170);plt.close(fig)
    # Human-readable record, with unambiguous row-level failure reporting.
    lines=['# 本轮误差分析与控制对照','',summary['默认选择'],'',summary['原因'],'', '所有实验记录见全部实验结果.csv和实验索引.json；失败没有删除或补零。', '',
           '噪声配对统计：','```json',json.dumps(stats,ensure_ascii=False,indent=2),'```','', '数值步长检查：','```json',json.dumps(step,ensure_ascii=False,indent=2),'```']
    (ROOT/'本轮结果与图表说明.md').write_text('\n'.join(lines),encoding='utf-8')
    # Assemble actual results into the detailed methodological report.
    text=(BASE.parent/'报告/误差分析_支撑文件/方法正文.md').read_text(encoding='utf-8')
    resulttext='\n\n## 11. 本次真实仿真结果与选择\n\n预定18次动力学运行已结束。成功记录与失败记录均保留；每次记录含参数快照、控制诊断和原始CSV。运输参考为单圈八字约60.55秒，当前日常交互仍为两圈，不能把单圈结果冒充已重新完成两圈。\n\n'
    resulttext+='| 工况 | 现有积分时间加权RMSE（mm） | 复合候选时间加权RMSE（mm） | 解释 |\n|---|---:|---:|---|\n'
    for condition,label in [('ideal','理想'),('mass_bias','质量/惯量增加15%')]:
        a,b=find('integral_filtered',condition),find('composite_filtered',condition)
        resulttext+='| %s | %.4f | %.4f | 候选减少%.1f%% |\n'%(label,1000*metric(a),1000*metric(b),100*(1-metric(b)/metric(a)))
    a,b=summary['噪声基线平均RMSE_米'],summary['噪声候选平均RMSE_米']
    resulttext+='| 噪声＋40ms通信延迟，6种子均值 | %.4f | %.4f | 候选增加%.1f%% |\n'%(1000*a,1000*b,100*(b/a-1))
    resulttext+='\n六组配对的候选减现有均值为%.4fmm，近似95%%t区间为[%.4f, %.4f]mm。区间位于正侧，说明这组预定条件下候选退化；不等于所有噪声强度下都退化，也不等于否定复合误差方法。\n'%(1000*stats['候选减基线均值'],lo,hi)
    resulttext+='\n| 种子 | 现有RMSE（mm） | 候选RMSE（mm） | 候选减现有（mm） |\n|---|---:|---:|---:|\n'
    for seed,(a,b) in zip(seeds,pairs):resulttext+='| %d | %.4f | %.4f | %.4f |\n'%(seed,1000*metric(a),1000*metric(b),1000*(metric(b)-metric(a)))
    resulttext+='\n![分工况对照](../数据/误差分析验证_20261105/对照01_分工况位置误差.png)\n\n![质量偏差补偿](../数据/误差分析验证_20261105/对照02_质量偏差与补偿过程.png)\n\n![配对结果](../数据/误差分析验证_20261105/对照03_六组配对结果.png)\n'
    resulttext+='\n### 11.1 分解后发现了什么\n\n'
    for name,label in [('integral_filtered','现有积分'),('composite_filtered','复合候选')]:
        a=find(name,'mass_bias')['analysis'];g=a['全程位置'];tail=a['末段三秒位置']
        resulttext+='质量失配下，%s的平均偏差向量模为%.3fmm，去均值波动RMS为%.3fmm，末段三秒RMSE为%.3fmm。\n\n'%(label,g['偏差向量模_米']*1000,g['去均值波动RMS_米']*1000,tail['时间加权RMSE_米']*1000)
    resulttext+='候选降低了这组质量失配中的偏差和动态项。噪声条件下，两种方法的估计位置误差相近，内环误差也不是简单同向变化；反馈增益与速度误差参与可能改变噪声响应，但尚需匹配有效增益的消融才能确认具体因果，不能把所有变化都归为滤波失效。\n'
    resulttext+='\n### 11.2 数值检查与失败\n\n'
    resulttext+='质量失配候选在0.005与0.0025秒物理步长、相同0.01秒控制周期下，共同采样时刻最大位置差为%.9fm，时间加权RMSE差为%.9fm。只是一组工况的步长敏感性检查，不是全模型收敛证明。\n'%(step['共同采样时刻最大位置差_米'],step['时间加权RMSE差_米'])
    for item in failures:resulttext+='\n失败工况：%s。原因记录：%s。预热失败时无运输段样本，不能生成完整任务RMSE或当作0误差。\n'%(str(item['case']),str(item['异常']))
    resulttext+='\n所有完成运行的总推力裁剪次数、倾角和绳长残差见全部实验结果.csv；不把“未裁剪”称为完整电机或碰撞安全。各次上游源码哈希检查未改变。代码1未改，未重新做实机试验。\n'
    resulttext+='\n## 12. 工程决定与下一步\n\n'+summary['默认选择']+'。'+summary['原因']+'\n\n'
    resulttext+='默认控制器没有被悄悄替换。候选可在参数设置/当前控制实验.json中选择composite_filtered，需先结束当前场景再启动；建议仅作研究对照，不保证实际运输。未来每次正常分析自动输出分层误差JSON、CSV及有数据支持的图。\n\n'
    resulttext+='本次完成的是可重复的误差诊断和候选优化验证，不是得到一个所有工况都更优的控制器。下一步优先做匹配有效增益的消融、更多任务与质量/质心/绳长组合，再决定是否需要偏差观测或全系统NMPC。对已看到的种子继续反复调参后，必须另留新的独立验证种子，不能用同一批数据宣称泛化。\n'
    path=BASE.parent/'报告/协同吊运分层误差分析与控制改进报告_20261105.md'
    body,refs=text.split('## 参考文献与官方资料',1)
    path.write_text(body+resulttext+'\n\n## 参考文献与官方资料'+refs,encoding='utf-8')
    print(json.dumps(summary,ensure_ascii=False,indent=2))

if __name__=='__main__':main()
