"""Small physical scenarios for native propagation; not closed-loop recovery claims."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import json,csv,hashlib
from pathlib import Path
import numpy as np
from synchronous_transport import BASE,SOURCE,load_parameters,UpstreamPlant
from data_paths import new_run_directory

def run_case(kind):
    p,u=load_parameters(BASE/'参数设置/论文参考三机科研平台_代理参数/profile.json');plant=UpstreamPlant(p,u)
    if kind=='slack_to_taut':
        for i in range(3):plant.state[13*(i+1)+2]-=.01;plant.state[13*(i+1)+5]=.5
    elif kind=='taut_to_slack':
        for i in range(3):plant.state[13*(i+1)+5]=-.1
    plant.model.cable_is_slack=plant.integration.classify(plant.state).astype(float)
    out=new_run_directory(BASE.parent/'数据','原生绳事件专项_20261109')
    failure=None;duration=2. if kind=='hover' else .08;dt=.001
    initial=plant.state.copy()
    try:
        for k in range(int(round(duration/dt))):
            plant.integration.sample(k*dt,plant.state)
            plant.step(k*dt,dt)
        plant.integration.sample(duration,plant.state)
    except Exception as exc:failure=repr(exc)
    plant.integration.write(out)
    cfg={'场景':kind,'说明':'空中物理专项，不是运输或已验证松绳恢复控制。短索/速度为明确测试初态，后续状态由原生方程与冲击计算。','初始状态':initial.tolist(),'载荷质量_千克':p.mass,'原生推进':plant.integration.metadata(),'对象输入':'固定原悬停总推力/力矩，不是参考状态赋值','步长_秒':dt}
    (out/'初始参数与来源.json').write_text(json.dumps(cfg,ensure_ascii=False,indent=2),encoding='utf-8')
    result={'场景':kind,'异常':failure,'物理时间_秒':plant.integration.time,'松紧切换数':sum(e['类型']=='松紧事件' for e in plant.integration.events),'冲击数':sum(e['类型']=='重张紧冲击' for e in plant.integration.events),'状态变化范数':float(np.linalg.norm(plant.state-initial)),'末状态松索':plant.model.cable_is_slack.tolist()}
    (out/'结果摘要.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    (out/'实验说明.md').write_text('# 原生绳索事件物理专项\n\n'+json.dumps(cfg,ensure_ascii=False,indent=2)+'\n\n'+json.dumps(result,ensure_ascii=False,indent=2)+'\n\n绳长与松索状态图看事件是否按原版计算，载荷高度图看冲击前后响应。它们不是飞控稳定运输验收。',encoding='utf-8')
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from uav_data_report import register_plot_font
    font=Path('/mnt/c/Windows/Fonts/msyh.ttc');register_plot_font(font_manager,font)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=str(font)).get_name(),'axes.unicode_minus':False})
    a=np.array(plant.integration.samples);x=a[:,2:2+52]
    from rotor_tm_utils import utilslib
    lengths=np.array([[np.linalg.norm(row[13*(i+1):13*(i+1)+3]-row[:3]-utilslib.QuatToRot(row[6:10])@p.rho_vec_list[:,i]) for i in range(3)] for row in x])
    fig,axes=plt.subplots(3,1,figsize=(10,8),sharex=True)
    for i in range(3):axes[0].plot(a[:,0],lengths[:,i],label='绳%d'%(i+1));axes[1].step(a[:,0],a[:,54+i],where='post',label='绳%d'%(i+1))
    axes[0].axhline(1.,color='black',ls='--',label='自然长度');axes[0].set_ylabel('吊点距离（m）')
    axes[1].set_ylabel('松索标志 1松 0紧');axes[2].plot(a[:,0],x[:,2]);axes[2].set(ylabel='载荷高度（m）',xlabel='物理时间（s）')
    axes[0].set_title(kind+'：固定输入的原生物理事件检查，不是控制器恢复试验')
    for ax in axes:ax.grid(alpha=.25)
    axes[0].legend();axes[1].legend();fig.tight_layout();fig.savefig(out/'原生绳事件与载荷响应.png',dpi=130);plt.close(fig)
    return {'目录':str(out),'结果':result,'CSV_SHA256':hashlib.sha256((out/'原生物理状态.csv').read_bytes()).hexdigest()}
if __name__=='__main__':
    records=[run_case(k) for k in ['hover','slack_to_taut','taut_to_slack']]
    target=group_path(BASE.parent/'数据','原生绳事件专项_20261109/本批实验索引.json');target.write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(records,ensure_ascii=False),flush=True)
