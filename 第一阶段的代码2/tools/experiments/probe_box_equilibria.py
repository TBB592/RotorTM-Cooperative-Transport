"""Original-dynamics static checks for prepared box cases, not transport proof."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import json,hashlib
import numpy as np
from literature_basis import BASE,SOURCE
from data_paths import new_run_directory
from synchronous_transport import load_parameters,UpstreamPlant
from run_box_validation import prepare

def main():
    records=[]
    for case in prepare():
        profile=BASE/case['真实配置'];p,u=load_parameters(profile);plant=UpstreamPlant(p,u)
        initial=plant.state.copy();forces=plant.model.uav_F.copy()
        folder=new_run_directory(BASE.parent/'数据','箱体静平衡检查_20261109')
        plant.integration.sample(0,plant.state)
        dt=.005
        for step in range(400):
            plant.step(step*dt,dt)
            if step%10==9:plant.integration.sample((step+1)*dt,plant.state)
        plant.integration.write(folder)
        result={'实验名称':case['名称'],'范围':'静态平衡2秒，无轨迹控制，不证明运输通过',
                '真实参数组':json.loads(profile.read_text(encoding='utf-8')),
                '各机固定总推力_牛':forces.tolist(),'真实质量_千克':p.mass,
                '状态最大偏移':float(abs(plant.state-initial).max()),
                '最大位置漂移_米':float(np.linalg.norm(plant.state[:3]-initial[:3])),
                '原生事件数':len(plant.integration.events),'时长_秒':plant.integration.time,
                '上游源码SHA256':hashlib.sha256((SOURCE/'rotor_tm_sim/src/rotor_tm_sim/simulation_base.py').read_bytes()).hexdigest()}
        (folder/'静平衡结果.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
        (folder/'实验说明.md').write_text('# '+case['名称']+'静平衡检查\n\n'+json.dumps(result,ensure_ascii=False,indent=2)+'\n\n原生物理状态.csv记录全部状态和施加力；不等于控制器已能应对该参数的运输。',encoding='utf-8')
        records.append({'目录':str(folder),**result})
    (group_path(BASE.parent/'数据','箱体静平衡检查_20261109/真实检查索引.json')).write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps([{'名称':x['实验名称'],'漂移':x['最大位置漂移_米'],'事件':x['原生事件数']} for x in records],ensure_ascii=False))

if __name__=='__main__':main()
