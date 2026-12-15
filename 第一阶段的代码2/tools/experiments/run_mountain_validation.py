"""Run a fixed list of feedback seeds without modifying the interactive defaults."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
import os
from pathlib import Path

from large_mountain_ground_cycle import CODE, integrated_run

ROOT = CODE.parent
SEEDS = tuple(range(6200, 6230))


def run_one(seed):
    import mujoco
    folder, result = integrated_run(mujoco, 'noise_delay_actuator', seed,
                                    takeoff_controller='formation_matched')
    return {'种子': seed, '目录': folder.relative_to(ROOT).as_posix(),
            '通过': result['通过'], '异常': result['异常']}


def main():
    parser = argparse.ArgumentParser(description='三机山地联合验收，固定反馈种子6200至6229')
    parser.add_argument('--jobs', type=int, default=1)
    parser.add_argument('--output', type=Path, required=True, help='新建的索引目录，完整记录仍存入数据目录')
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error('--jobs 必须为正数')
    args.output.mkdir(parents=True, exist_ok=False)
    plan = {'反馈种子': SEEDS, '工况': 'noise_delay_actuator', '控制器': 'formation_matched'}
    (args.output / '计划.json').write_text(json.dumps(plan, ensure_ascii=False, indent=2), encoding='utf-8')
    for key in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
        os.environ[key] = '1'
    passed = 0
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        jobs = {pool.submit(run_one, seed): seed for seed in SEEDS}
        for job in as_completed(jobs):
            record = job.result()
            line = json.dumps(record, ensure_ascii=False)
            (args.output / f"{jobs[job]}.json").write_text(line+'\n', encoding='utf-8')
            print(line, flush=True)
            passed += int(record['通过'])
    print(f'{passed}/{len(SEEDS)}', flush=True)
    return 0 if passed == len(SEEDS) else 2


if __name__ == '__main__':
    raise SystemExit(main())
