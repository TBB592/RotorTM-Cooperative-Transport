"""External, source-labelled research case; never modifies RotorTM equations."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
from pathlib import Path
import hashlib
import json
import yaml
from literature_basis import BASE, SOURCE, COMMIT, validate_inertia

PAPER = 'https://arxiv.org/html/2501.18802v2'
NAME = 'research600'
DIRECTORY = '论文参考三机科研平台_代理参数'


def make_parameters():
    root = SOURCE / 'rotor_tm_config/config'
    def read(rel):
        return yaml.safe_load((root/rel).read_text(encoding='utf-8'))
    payload = read('load_params/triangular_payload.yaml')
    uav = read('uav_params/hummingbird.yaml')
    mechanism = read('attach_mechanism/cable/3_robots_triangular_payload_1m.yaml')
    pg = read('control_params/triangular_payload_cooperative_cable_gains.yaml')
    ug = read('control_params/hummingbird_control_gains.yaml')
    old_payload_mass, old_uav_mass = payload['mass'], uav['mass']
    payload['mass'], uav['mass'], uav['uav_name'] = 1.4, .6, NAME
    for body, old, gains in [(payload, old_payload_mass, pg), (uav, old_uav_mass, ug)]:
        ratio = body['mass']/old
        body['inertia'] = {k: float(v*ratio) for k, v in body['inertia'].items()}
        validate_inertia(body['inertia'])
        for key in ['rot', 'ang']:
            gains[key] = {axis: float(value*ratio) for axis, value in gains[key].items()}
    mechanism['robot_list'] = [NAME]*3
    mechanism['num_of_robots'] = 3
    mechanism['cable_length'] = [1., 1., 1.]
    max_force = uav['num_props']*uav['motor_coefficients']*uav['max_rpm']**2
    hover = (uav['mass']+payload['mass']/3)*9.81
    audit = {
        '课题主线': '复杂刚性载荷多无人机协同吊运受力协调、摆动抑制与稳定控制；文献是依据，RotorTM是工具',
        '完整实机标定': False,
        '论文直接采用': {'来源': PAPER, '位置': 'Experimental Setup；Table 1',
            '无人机数量': 3, '单机质量_千克': .6, '载荷总质量_千克': 1.4, '绳长_米': 1.,
            '低速参考速度_米每秒': 1., '低速参考加速度_米每二次方秒': .5,
            '后续挑战速度_米每秒': 5., '说明': '本次没有移植论文控制算法，也未宣称达到5m/s'},
        '上游代理': {'提交': COMMIT, '无人机': 'RotorTM hummingbird 参数作显式代理，不是论文改装Agilicious实机标定',
            '质量变化假设': '固定几何，质量均匀分布同比变化，I新=I旧*m新/m旧；不是重新测量',
            '载荷': '原版三角刚体几何和吊点不变；总质量改为1.4kg，全部惯量同比缩放；不是论文篮筐CAD',
            '无人机显示': '沿用原版hummingbird图形，仅作可视化，不代表Agilicious尺寸',
            '动力': '保留原版hummingbird桨数、转速和推力系数；未用20N反推伪造电机系数',
            '姿态增益': '按同轴惯量比例归一，保持局部小角度名义PD带宽；其余控制律及增益保持上游',
            'max_angle': '80度来自上游字段，不是本项目安全限值，也不代表运行中已执行约束'},
        '静力核算': {'条件': '对称竖直张紧绳、无风、零加速度；不等于动态可行性',
            '单绳张力_牛': payload['mass']*9.81/3,
            '单机竖直悬停推力_牛': hover,
            '代理名义最大推力_牛': max_force,
            '名义推力余量比例': 1-hover/max_force,
            '说明': '余量低于20%；20%只是旧工况研究门槛而非行业标准。本工况只允许作为代理研究，不能解释为实机任务通过。'},
        '模型边界': ['原版刚体无人机与刚体载荷、无质量不可伸长绳',
            '上游初始化为竖直绳索和空中初始状态，无地面起飞',
            '无人机连接点在质心，未复现论文质心下方3cm的连接点',
            '完整旋翼包络与相互气流尚未验证',
            '推力力矩直接进入方程，名义最大值用于事后核算，不代表原版实现旋翼饱和',
            '不含论文OCP规划器、INDI、载荷EKF；仍用原版几何协同控制',
            '积分时间与墙钟参考时间一致性仍需专门验证'],
        '后续需补依据': ['改装机惯量与动力标定', '实际旋翼及机体几何', '具体应急物品的形状、质心和姿态要求'],
        '资料实际作用': [
            {'依据': PAPER, '应用': '三机、质量、绳长与速度分级', '验证': '先静力核对，再逐级运输，不直接移植成功结论'},
            {'依据': 'RotorTM固定提交的YAML和源码', '应用': '完整刚体与绳索动力学、基础控制器、外部参数接口', '验证': '参数可读、惯量校验及运行源码哈希'},
            {'依据': '组员仓库30a08ac的证据分级与步长比较方法', '应用': '来源分级及后续数值收敛实验设计', '验证': '未移植质点弹性绳模型、未将其记录当作本项目数据'}]}
    if hover >= max_force:
        raise ValueError('代理静态推力不足，禁止生成当前参考工况')
    return payload, mechanism, uav, pg, ug, audit


def build(destination=None):
    dst = Path(destination) if destination is not None else BASE/'参数设置'/DIRECTORY
    dst.mkdir(parents=True, exist_ok=True)
    p, m, u, pg, ug, audit = make_parameters()
    items = {'payload.yaml': p, 'mechanism.yaml': m, NAME+'.yaml': u,
             'payload_gains.yaml': pg, NAME+'_control_gains.yaml': ug}
    for name, obj in items.items():
        (dst/name).write_text(yaml.safe_dump(obj, allow_unicode=True), encoding='utf-8')
    profile = {'构型': {'n': 3, 'label': '三机科研平台论文参考工况（惯量与动力为上游代理）'},
        '文件': {'payload': 'payload.yaml', 'mechanism': 'mechanism.yaml', 'gains': 'payload_gains.yaml'},
        '任务': {'半径_米': 1., '周期_秒': 20., '终点保持_秒': 5.},
        '资料应用': audit}
    path = dst/'profile.json'
    path.write_text(json.dumps(profile, ensure_ascii=False, indent=2), encoding='utf-8')
    (dst/'参数与来源.md').write_text('# 当前参考参数与适用边界\n\n本工况采用论文质量尺度，尚非完整Agilicious实机模型。\n\n```json\n'+json.dumps(audit, ensure_ascii=False, indent=2)+'\n```\n', encoding='utf-8')
    files = {name: hashlib.sha256((dst/name).read_bytes()).hexdigest() for name in items}
    (dst/'生成文件SHA256.json').write_text(json.dumps(files, indent=2), encoding='utf-8')
    return path


if __name__ == '__main__':
    print(build())
