"""Check that the only paired change is the post-contact command envelope."""
import argparse
import csv
import json
from pathlib import Path

from assess_mountain_comparisons import CANDIDATE, check_case
from assess_mountain_validation import (ROOT, audit, compare_prefix, digest, read, records,
                                        reference_samples, require, terminal_metrics)
from run_shutdown_pairs import PROFILES, SEEDS


def assess(index, output):
    plan = [[s, p] for s in SEEDS for p in PROFILES]
    require(json.loads(read(index/'计划.json')) == plan, '停机配对计划不符')
    mission, reference = reference_samples()
    rows, files = [], {}
    versions = set()
    for seed in SEEDS:
        histories = []
        identities = []
        for profile in PROFILES:
            key = f'{seed}_{profile}'
            record = json.loads(read(index/(key+'.json')))
            require((record['种子'], record['减推']) == (seed, profile), '种子或减推索引错误')
            folder = ROOT/record['目录']
            cfg = json.loads(read(folder/'输入参数.json'))
            result = json.loads(read(folder/'结果摘要.json'))
            require(cfg['停机减推曲线'] == result['停机减推曲线'] == profile and
                    cfg['停机减推时间_秒'] == 1.5, '减推方式或时长不符')
            check_case(folder, cfg, mission, seed, 'combined', CANDIDATE)
            versions.add(json.dumps(cfg['模块SHA256'], sort_keys=True))
            identities.append({k: v for k, v in cfg.items() if k != '停机减推曲线'})
            stats = audit(folder, seed, mission, reference, CANDIDATE, nominal=False)
            require(record['通过'] is stats['通过'] and record['异常'] == stats['异常'], '验收结果与索引不一致')
            h = records(folder, '山地连续接触原始记录.csv')
            histories.append(h)
            tail = terminal_metrics(h)
            failures = [name for name, ok in result['各项'].items() if not ok]
            rows.append({'种子': seed, '减推': profile, '通过': stats['通过'],
                         '失败项': '、'.join(failures), **tail,
                         '结束_秒': stats['结束_秒'], '末秒最大水平误差_米': stats['末秒最大水平误差_米'],
                         '推力硬裁剪周期': stats['推力硬裁剪周期'], '力矩硬裁剪周期': stats['力矩硬裁剪周期']})
            files[key] = {'目录': record['目录'], 'SHA256': {
                f.name: digest(f) for f in sorted(folder.iterdir()) if f.is_file()}}
            print(key, stats['通过'], failures, flush=True)
        require(identities[0] == identities[1], '两侧除减推曲线外的参数应相同')
        require(files[f'{seed}_linear']['SHA256']['模型.xml'] == files[f'{seed}_septic']['SHA256']['模型.xml'],
                '两侧物理模型不同')
        prefix = compare_prefix(*histories)
        for row in rows[-2:]:
            row['减推前一致周期数'] = prefix
    require(len(versions) == 1, '批次模块版本不一致')
    output.mkdir(parents=True, exist_ok=True)
    with (output/'停机对照.csv').open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    (output/'记录索引.json').write_text(json.dumps(
        {'模块SHA256': json.loads(versions.pop()), '各次': files}, ensure_ascii=False, indent=2), encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='复核触地减推对照、减推前全量数据和实际末秒残留推力')
    parser.add_argument('index', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    assess(args.index, args.output)
