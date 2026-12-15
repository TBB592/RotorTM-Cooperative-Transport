"""Compare only the post-contact command shape under identical combined stresses."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
from pathlib import Path

from run_mountain_validation import ROOT, integrated_run

SEEDS = tuple(range(6500, 6505))
PROFILES = ('linear', 'septic')


def run_one(seed, profile):
    import mujoco
    folder, result = integrated_run(mujoco, 'noise_delay_actuator', seed,
                                    takeoff_controller='preview_matched', stress='combined',
                                    shutdown_profile=profile)
    return {'种子': seed, '减推': profile, '通过': result['通过'], '异常': result['异常'],
            '目录': folder.relative_to(ROOT).as_posix()}


def main():
    parser = argparse.ArgumentParser(description='五个独立种子，联合扰动触地减推配对')
    parser.add_argument('index', type=Path)
    parser.add_argument('--jobs', type=int, default=1)
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error('并发数须为正')
    args.index.mkdir(parents=True, exist_ok=False)
    trials = [(seed, profile) for seed in SEEDS for profile in PROFILES]
    (args.index/'计划.json').write_text(json.dumps(trials, indent=2), encoding='utf-8')
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        work = [pool.submit(run_one, *trial) for trial in trials]
        for job in as_completed(work):
            result = job.result()
            line = json.dumps(result, ensure_ascii=False)
            name = f"{result['种子']}_{result['减推']}.json"
            (args.index/name).write_text(line+'\n', encoding='utf-8')
            print(line, flush=True)


if __name__ == '__main__':
    main()
