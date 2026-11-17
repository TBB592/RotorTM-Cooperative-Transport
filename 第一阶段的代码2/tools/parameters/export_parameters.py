"""Export the active engineering configuration, never substitute missing values."""
from pathlib import Path
import sys,json,hashlib
for parent in Path(__file__).resolve().parents:
    if (parent/'project_paths.py').exists():sys.path.insert(0,str(parent));break
from project_paths import ROOT
from profile_selection import profile_pair
from data_paths import group_path
import yaml

def main():
    true,estimated=profile_pair()
    settings=json.loads((ROOT/'参数设置/当前控制实验.json').read_text(encoding='utf-8'))
    task=json.loads((ROOT/'参数设置/运输任务/当前运输任务.json').read_text(encoding='utf-8'))
    profiles={}
    for label,p in [('真实对象',true),('控制器估计',estimated)]:
        profiles[label]={'配置组':json.loads(p.read_text(encoding='utf-8')),'YAML参数':{f.name:yaml.safe_load(f.read_text(encoding='utf-8')) for f in p.parent.glob('*.yaml')},'文件SHA256':{f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in p.parent.glob('*') if f.is_file()}}
    allocator=json.loads((ROOT/'参数设置/约束分配设置.json').read_text(encoding='utf-8'))
    record={'选择':settings,'运输任务':task,'参数':profiles,'约束分配':allocator,
       '执行与数值':{'控制周期_秒':.01,'物理外部间隔_秒':settings['物理积分步_秒'],'积分器':'原生RK23＋同状态EOM缓存同步适配','相对容差':.001,'绝对容差':.000001,'当前积分增益':.35,'积分加速度补偿各轴上限_米每二次方秒':.8,'总推力下限_牛':0.,'执行器接口':'总推力＋力矩，未实现单电机转速及完整混控'},
       '真实与代理边界':{'论文直接参考':'三机、单机质量0.6kg、论文总能力20N、1m绳；不是完整实机','箱体设计':'0.6×0.5×0.3m、均匀本体1.4kg加可选点配重','未标定':'无人机惯量、机臂和网格、旋翼系数沿用代理；20N不是由代理电机参数推出','增益':'原值与级联带宽公式均见实际YAML和级联设计，非厂家认证','未执行字段':'max_angle、最小转速及omg等字段不能仅凭存在就称运行中有约束或反馈，需看实际控制分支'}}
    nmpc_file=ROOT/'参数设置/NMPC设置.json'
    record['NMPC求解设置']=json.loads(nmpc_file.read_text(encoding='utf-8')) if nmpc_file.exists() else {}
    recent=sorted([*group_path(ROOT.parent/'数据','箱体NMPC实际应用_20261110').glob('第*/初始参数与来源.json'),*group_path(ROOT.parent/'数据','箱体NMPC改进验证_20261110').glob('第*/初始参数与来源.json')],key=lambda p:p.stat().st_mtime)
    if recent:
        recorded=json.loads(recent[-1].read_text(encoding='utf-8'))
        record['最近实际NMPC参数快照']={'来源':str(recent[-1].relative_to(ROOT.parent)), '设置':recorded.get('NMPC设置'),'说明':'历史运行快照；下次求解设置以当前NMPC设置.json为准'}
    out=group_path(ROOT.parent/'数据','初始参数')/'当前工程参数';out.mkdir(parents=True,exist_ok=True)
    (out/'初始参数.json').write_text(json.dumps(record,ensure_ascii=False,indent=2),encoding='utf-8')
    lines=['# 当前工程初始参数','', '本文件由实际选中配置导出，不是手填成功参数。配置修改后重启才生效；每次实验另存当次快照。','', '## 当前选择','', '```json',json.dumps(settings,ensure_ascii=False,indent=2),'```','', '## 运输任务','', '```json',json.dumps(task,ensure_ascii=False,indent=2),'```']
    names={'mass':'质量（千克）','arm_length':'机臂长度（米，代理）','num_props':'旋翼数量','max_rpm':'最大转速字段（转/分，代理）','min_rpm':'最小转速字段（当前未建立转速执行约束）','motor_coefficients':'推力系数字段（牛/转速平方，代理）','max_angle':'倾角字段（度，不等于已执行任务限制）','mesh_path':'显示网格','uav_name':'无人机模型标识','cable_length':'绳长（米）','rho':'吊点相对质心（米）','robot_list':'无人机列表','num_of_robots':'无人机数量','mechanism_type':'连接类型','inertia':'惯量（千克平方米）','pos':'位置反馈增益','vel':'速度反馈增益','rot':'姿态反馈增益','ang':'角速度反馈增益','xi':'绳方向反馈增益','omg':'上游omg字段（不直接认定当前生效）'}
    for label,data in profiles.items():
        lines+=['','## '+label,'','配置组：`'+str((true if label=='真实对象' else estimated).relative_to(ROOT))+'`','', '```json',json.dumps(data['配置组'],ensure_ascii=False,indent=2),'```']
        for file,values in data['YAML参数'].items():
            lines+=['','### '+file,'','|参数含义|配置字段|数值|','|---|---|---|']
            for key,value in values.items():lines.append('|'+names.get(key,key)+'|'+key+'|'+json.dumps(value,ensure_ascii=False)+'|')
    for key in ['约束分配','执行与数值','真实与代理边界','NMPC求解设置','最近实际NMPC参数快照']:
        lines+=['','## '+key,'','```json',json.dumps(record.get(key,{}),ensure_ascii=False,indent=2),'```']
    (out/'初始参数.md').write_text('\n'.join(lines),encoding='utf-8');print(out/'初始参数.md')

if __name__=='__main__':main()
