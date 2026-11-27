"""Common recorded-data stage acceptance and paired statistics; never edit samples."""
import sys,json,csv
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import t as student
R=next(p for p in Path(__file__).resolve().parents if (p/'project_paths.py').is_file());sys.path.insert(0,str(R));import project_paths
from core_charts import columns
from corridor_environment import minimum_center_distance
from transport_acceptance import assess
from simple_results import publish_safely
G=R.parent/'数据/05_其他实验/阶段补齐_20261114';D=R.parent/'报告/阶段任务落实_20261114'

def native_columns(path):
 with Path(path).open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
 def value(v):return 1. if v=='True' else 0. if v=='False' else float(v)
 return {k:np.array([value(v[k]) for v in rows]) for k in rows[0]} if rows else {}

def matched_clock(recorded, expected):
    """Match logged copies of the same clock, allowing floating-point rounding only."""
    nearest = np.searchsorted(recorded, expected)
    before = np.clip(nearest - 1, 0, len(recorded) - 1)
    after = np.clip(nearest, 0, len(recorded) - 1)
    indices = np.where(abs(recorded[before] - expected) <= abs(recorded[after] - expected),
                       before, after)
    return indices, abs(recorded[indices] - expected) <= 1e-6


def tension_coverage(folder, task_clock, rho):
    summary = {'需覆盖状态采样数': len(task_clock), '匹配状态采样数': 0,
               '覆盖完整': False, '记录松弛采样数': 0}
    try:
        native = native_columns(folder / '原生物理状态.csv')
        force = columns(folder / '挂点测力反馈.csv')
        native_task = native['任务时间_秒']
        native_clock = native['物理时间_秒']
        force_clock = force['物理时间_秒']
        if not all(len(t) and np.isfinite(t).all() and np.all(np.diff(t) > 0)
                   for t in (native_task, native_clock, force_clock, task_clock)):
            raise ValueError('状态与测力时钟须有限且严格递增')

        # Native state records both clocks. Do not infer a fixed launch delay.
        native_index, has_state = matched_clock(native_task, task_clock)
        force_index, has_force = matched_clock(force_clock, native_clock[native_index])
        matched = has_state & has_force
        summary['匹配状态采样数'] = int(matched.sum())
        if not matched.all():
            raise ValueError('部分任务采样缺少同一物理时刻的原生状态或测力')
        if len(np.unique(native_index)) != len(task_clock) or len(np.unique(force_index)) != len(task_clock):
            raise ValueError('采样之间未一一对应')

        n = len(rho)
        state = np.column_stack([native[f'原版状态向量第{i}项'][native_index]
                                 for i in range(13 * (n + 1))])
        slack = np.column_stack([native[f'无人机{i+1}绳索松弛'][native_index] for i in range(n)])
        forces = np.stack([np.column_stack([force[f'吊点{i+1}仿真真值受力{a}_牛'][force_index]
                                            for a in 'XYZ']) for i in range(n)], axis=1)
        if not np.isfinite(state).all() or not np.isfinite(forces).all() or not np.isin(slack, [0., 1.]).all():
            raise ValueError('状态、绳索松弛标记或仿真测力无效')
        rotation = Rotation.from_quat(state[:, [7, 8, 9, 6]]).as_matrix()
        anchors = state[:, None, :3] + np.einsum('kij,nj->kni', rotation, rho)
        directions = state.reshape(len(state), n + 1, 13)[:, 1:, :3] - anchors
        lengths = np.linalg.norm(directions, axis=2)
        if not np.isfinite(lengths).all() or np.any(lengths <= 1e-12):
            raise ValueError('记录的绳索几何退化')
        tension = np.einsum('kni,kni->kn', directions, forces) / lengths
        if not np.isfinite(tension).all():
            raise ValueError('仿真测力投影非有限')
        summary.update(覆盖完整=True, 记录松弛采样数=int(np.count_nonzero(np.any(slack == 1., axis=1))))
        return float(tension.min()), summary
    except (OSError, KeyError, TypeError, ValueError) as exc:
        summary['缺失或无效原因'] = str(exc)
        return None, summary


def actuator_coverage(folder, task_clock, n, control_dt):
    """Require full controller-cadence telemetry in the sampled task window."""
    report = {'覆盖完整': False}
    try:
        native = native_columns(folder / '原生物理状态.csv')
        trace = columns(folder / '执行器请求与实际.csv')
        native_task, native_clock = native['任务时间_秒'], native['物理时间_秒']
        clock = trace['物理时间_秒']
        if not np.isfinite(control_dt) or control_dt <= 0:
            raise ValueError('控制周期无效')
        if not all(len(t) and np.isfinite(t).all() and np.all(np.diff(t) > 0)
                   for t in (native_task, native_clock, clock, task_clock)):
            raise ValueError('执行器及状态时钟必须有限且严格递增')
        indices, matched = matched_clock(native_task, task_clock)
        if not matched.all():
            raise ValueError('缺少任务时刻的原生状态')
        edges, matched = matched_clock(clock, native_clock[indices[[0, -1]]])
        if not matched.all():
            raise ValueError('状态与执行器记录的任务起止时刻不匹配')
        span = slice(edges[0], edges[1] + 1)
        if not np.allclose(np.diff(clock[span]), control_dt, rtol=0., atol=1e-6):
            raise ValueError('任务期间缺少控制周期的执行器数据')
        def difference(template):
            arrays = [np.column_stack([trace[field.format(kind=kind)][span] for field in template])
                      for kind in ('请求', '限幅后', '实际')]
            if not all(np.isfinite(a).all() for a in arrays):
                raise ValueError('执行器数据含非有限值')
            return np.abs(arrays[0] - arrays[1])
        thrust = difference([f'无人机{i}{{kind}}总推力_牛' for i in range(1, n+1)])
        moment = difference([f'无人机{i}{{kind}}力矩{axis}_牛米' for i in range(1, n+1) for axis in 'XYZ'])
        report.update(覆盖完整=True, 对齐控制周期数=len(clock[span]),
                      总推力限幅周期数=int(np.count_nonzero(np.any(thrust > 1e-8, axis=1))),
                      力矩限幅周期数=int(np.count_nonzero(np.any(moment > 1e-8, axis=1))),
                      推力最大请求超限_牛=float(thrust.max()),
                      力矩最大请求超限_牛米=float(moment.max()))
    except (OSError, KeyError, TypeError, ValueError) as exc:
        report['缺失或无效原因'] = str(exc)
    return report


def evaluate(folder):
    folder = Path(folder)
    result = json.loads((folder / '结果摘要.json').read_text(encoding='utf-8'))
    cfg = json.loads((folder / '初始参数与来源.json').read_text(encoding='utf-8'))
    samples = columns(folder / '中文采样数据.csv')
    terminal = assess(folder, render=False, publish=False)
    if not samples or not len(samples['任务时间_秒']):
        return {'通过': False, '原因': '无有效任务记录', '终点验收': terminal}

    profile = cfg['真实参数组']
    n = profile['构型']['n']
    rho = np.array(cfg['实际生效参数']['真实生效参数']['吊点相对质心_米'])
    vehicles = [np.column_stack([samples[f'无人机{i}位置{a}_米'] for a in 'XYZ'])
                for i in range(1, n + 1)]
    distances = [np.linalg.norm(vehicles[i] - vehicles[j], axis=1)
                 for i in range(n) for j in range(i)]
    minimum = float(min(a.min() for a in distances)) if distances else None
    radius = profile['几何']['无人机保守球半径_米']
    distance_limit = minimum_center_distance(radius, profile.get('控制约束', {}))
    diagnostic = columns(folder / '控制误差诊断.csv')
    peak_direction = (max(float(abs(diagnostic[f'无人机{i}绳向误差_度']).max())
                          for i in range(1, n + 1)) if diagnostic else None)
    min_tension, coverage = tension_coverage(folder, samples['任务时间_秒'], rho)
    checks = {
        '无运行异常': not result.get('异常') and result.get('完成', True) is not False,
        '记录及终点保持': terminal['终点条件通过'],
        '最大位置误差不超0.5米': result.get('最大位置误差_米', float('inf')) <= .5,
        '载荷倾角不超45度': result.get('载荷倾角峰值_度', float('inf')) <= 45,
        '机体保守包络分离': minimum is None or minimum > distance_limit,
        '张力记录覆盖': coverage['覆盖完整'],
        '实际正拉力': min_tension is not None and min_tension > .5 and coverage['记录松弛采样数'] == 0,
        '绳向误差不超10度': peak_direction is not None and peak_direction <= 10,
        '无总推力裁剪': result.get('总推力裁剪次数', 1) == 0,
        '上游源码未改': result.get('上游源码未改变', False),
    }
    actuator_check = None
    actuator_enabled = ((cfg.get('执行器模型') or {}).get('启用', False) or
                        ((cfg.get('研究实验配置') or {}).get('执行器') or {}).get('启用', False))
    if actuator_enabled:
        actuator_check = actuator_coverage(folder, samples['任务时间_秒'], n, cfg.get('控制周期_秒', .01))
        checks['执行器记录覆盖'] = actuator_check['覆盖完整']
        checks['无执行器硬裁剪'] = (actuator_check['覆盖完整'] and
            actuator_check['总推力限幅周期数'] == 0 and actuator_check['力矩限幅周期数'] == 0)
    allocation = columns(folder / '分配可行性.csv') if (folder / '分配可行性.csv').exists() else None
    if allocation:
        checks['虚拟分配不等式满足'] = float(allocation['最大不等式越界'].max()) < 1e-5
    record = {'通过': bool(all(checks.values())), '各项': {k: bool(v) for k, v in checks.items()},
              '终点验收': terminal, '最小实际拉力_牛': min_tension, '张力覆盖': coverage,
              '最小机间距离_米': minimum, '机间中心距离检查阈值_米': distance_limit,
              '绳向误差峰值_度': peak_direction, '执行器记录': actuator_check,
              '边界': '逐记录时刻验收，张力由仿真重构，未覆盖真实桨气动或连续碰撞'}
    (folder / '阶段统一验收.json').write_text(json.dumps(record, ensure_ascii=False, indent=2), encoding='utf-8')
    return record


def main():
 records=[]
 for parent in sorted(G.iterdir()):
  if not parent.is_dir():continue
  if '--foundation-only' in sys.argv and parent.name.startswith('配对种子'):continue
  finished=sorted(parent.glob('第*/结果摘要.json'))
  if not finished:continue
  f=finished[-1];folder=f.parent
  if not (folder/'初始参数与来源.json').exists():continue
  try:
   value=evaluate(folder);result=json.loads(f.read_text(encoding='utf-8'));records.append({'实验':parent.name,'目录':str(folder),'结果':result,'验收':value});print(parent.name,value['通过'],flush=True)
  except Exception as exc:records.append({'实验':parent.name,'目录':str(folder),'验收':{'通过':False,'核查异常':repr(exc)}});print(parent.name,repr(exc),flush=True)
 (D/('基础统一验收汇总.json' if '--foundation-only' in sys.argv else '阶段统一验收汇总.json')).write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')
 pairs=[]
 for seed in range(30):
  a=next((v for v in records if v['实验']==f'配对种子{seed:02d}_spread_integral'),None);b=next((v for v in records if v['实验']==f'配对种子{seed:02d}_spread_constrained'),None)
  if a and b:
   complete=bool(a['验收'].get('终点验收',{}).get('记录覆盖完整任务') and b['验收'].get('终点验收',{}).get('记录覆盖完整任务'))
   pairs.append({'种子':seed,'两者完整':complete,'基线通过':a['验收']['通过'],'候选通过':b['验收']['通过'],'RMSE配对差_米':b['结果']['位置RMSE_米']-a['结果']['位置RMSE_米'] if complete else None})
 delta=np.array([v['RMSE配对差_米'] for v in pairs if v['两者完整']]);mean=float(delta.mean()) if len(delta) else None;ci=None
 if len(delta)>1:
  margin=float(student.ppf(.975,len(delta)-1)*delta.std(ddof=1)/np.sqrt(len(delta)));ci=[mean-margin,mean+margin]
 stats={'预定配对数':30,'已有配对数':len(pairs),'完整配对数':len(delta),'基线统一验收成功数':sum(v['基线通过'] for v in pairs),'候选统一验收成功数':sum(v['候选通过'] for v in pairs),'配对RMSE均差_米_候选减基线':mean,'均差95%t区间_米':ci,'边界':'固定基础往返、状态噪声/40ms时延/初始速度的验证集；不包含执行器滞后或山地路线；未完整运行不参与RMSE均差，仍计失败。无显著差异不能称候选更优。','各配对':pairs}
 if '--foundation-only' not in sys.argv:(D/'三十种子配对统计.json').write_text(json.dumps(stats,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps({k:v for k,v in stats.items() if k!='各配对'},ensure_ascii=False),flush=True)
if __name__=='__main__':main()
