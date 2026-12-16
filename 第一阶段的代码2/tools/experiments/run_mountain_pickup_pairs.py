"""Compare original and staged cable take-up at fixed 24 s reference duration."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
import os
from pathlib import Path

from run_mountain_validation import ROOT, integrated_run

PROFILES = ('direct', 'staged')
CASES = ((6100, 'nominal', .002), (6100, 'combined', .002), (6100, 'combined', .001))
HOLDOUT = tuple(range(6700, 6710))


def trials():
    cases = CASES + tuple((seed, 'combined', .002) for seed in HOLDOUT)
    return [(*case, profile) for case in cases for profile in PROFILES]


def key(seed, case, dt, profile):
    return f'{case}_{seed}_{round(1000*dt)}ms_{profile}'


def simulate(seed, case, dt, profile):
    import mujoco as mj
    folder, result = integrated_run(mj, 'noise_delay_actuator', seed,
                                    takeoff_controller='preview_matched', stress=case,
                                    pickup_profile=profile, shutdown_profile='septic', physics_dt=dt)
    return {'种子': seed, '工况': case, '物理步_秒': dt, '起吊轨迹': profile,
            '目录': folder.relative_to(ROOT).as_posix(), '通过': result['通过'], '异常': result['异常']}


def main():
    parser = argparse.ArgumentParser(description='三对开发对照和十对新种子起吊对照')
    parser.add_argument('index', type=Path)
    parser.add_argument('--jobs', type=int, default=1)
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error('并发数必须为正')
    args.index.mkdir(parents=True, exist_ok=False)
    for name in ('OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'OMP_NUM_THREADS'):
        os.environ[name] = '1'
    plan = trials()
    (args.index/'计划.json').write_text(json.dumps(plan, indent=2), encoding='utf-8')
    count = 0
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        jobs = {pool.submit(simulate, *trial): key(*trial) for trial in plan}
        for item in as_completed(jobs):
            row = item.result()
            line = json.dumps(row, ensure_ascii=False)
            (args.index/(jobs[item]+'.json')).write_text(line+'\n', encoding='utf-8')
            print(line, flush=True)
            count += int(row['通过'])
    print(f'{count}/{len(plan)}')
    return 0 if count == len(plan) else 2


if __name__ == '__main__':
    raise SystemExit(main())
