"""Evidence only: never consumed by flight control or dynamics."""
import hashlib
import json
from pathlib import Path
from datetime import datetime, timezone, timedelta


def freeze_files(paths):
    files = []
    for path in sorted(set(Path(p).resolve() for p in paths)):
        if not path.is_file():
            continue
        content = path.read_bytes()
        entry = {'路径': str(path), '摘要': hashlib.sha256(content).hexdigest()}
        if path.suffix.lower() in ('.yaml', '.yml', '.launch'):
            entry['原始内容'] = content.decode('utf-8')
        files.append(entry)
    return files


def model_snapshot(model, root, argv, extra_paths=()):
    root = Path(root)
    paths = [p for p in root.rglob('*') if p.is_file() and p.suffix in ('.py', '.yaml', '.launch')
             and '.git' not in p.parts and '__pycache__' not in p.parts]
    for value in list(argv[1:]) + list(extra_paths):
        path = Path(value)
        if path.is_file():
            paths.append(path)
        elif path.is_dir():
            paths.extend(path.glob('*.yaml'))
    return {'schema': 1, '初始化时间_北京时间': datetime.now(timezone(timedelta(hours=8))).isoformat(),
            'files': freeze_files(paths), '仿真进程启动参数': list(argv),
            '实际初始状态向量': model.state.tolist(), '每刚体状态顺序': '位置三维、速度三维、四元数标量在前、机体系角速度三维',
            '刚体顺序': '载荷、各无人机；后接内部绳节点（如有）',
            '实际质量_千克': model.body_masses.tolist(), '实际惯量_千克平方米': model.inertias.tolist(),
            '实际各机最大推力_牛': model.max_thrust.tolist(), '实际重力加速度_米每二次方秒': float(model.gravity),
            '实际绳索参数': {key: value for key, value in vars(model.parameters).items()},
            '实际等效吊点_米': model.rho.tolist(), '自然绳长_米': model.lengths.tolist(),
            '证据范围': '模型初始化时的状态与磁盘快照；配置目录含未启用备选文件，不代表全部已加载。'}


def save_evidence(directory, frozen, current_parameters, task=None):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    records = frozen.get('files', [])
    config = directory / '参数文件快照'
    config.mkdir(exist_ok=True)
    for index, entry in enumerate(records):
        if '原始内容' in entry:
            (config / ('%03d_' % index + Path(entry['路径']).name)).write_bytes(entry['原始内容'].encode('utf-8'))
    result = {'启动证据完整': frozen.get('schema') == 1 and bool(records) and '实际初始状态向量' in frozen,
              '启动冻结证据': frozen, '保存时ROS参数': current_parameters, '本次任务设定': task,
              '限制': '旧场景没有启动冻结证据时不追补为完整；不证明硬件实测或控制有效。'}
    (directory / '实验配置与版本.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    return result
