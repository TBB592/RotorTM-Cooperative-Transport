"""Paired comparison under identical sensor seeds, gust functions and plant models."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
import os
from pathlib import Path

from run_mountain_validation import ROOT, integrated_run
from mountain_sensitivity import CASES

CONTROL = 'formation_matched'
CANDIDATE = 'preview_matched'
PAIRS = (CONTROL, CANDIDATE)
SINGLE_ARM = ('combined', 'staged')
DESIGNS = {
    'holdout': (range(6400, 6430), ('wind',)),
    'stress': (range(6300, 6303), tuple(name for name in CASES if name != 'nominal')),
    'recheck': (range(6300, 6303), ('slow', 'combined')),
    'combined': (range(6600, 6630), ('combined',)),
    'staged': (range(6800, 6830), ('combined',)),
}


def shutdown_for(batch):
    return 'septic' if batch in ('recheck', *SINGLE_ARM) else 'linear'


def pickup_for(batch):
    return 'staged' if batch == 'staged' else 'direct'


def design(batch):
    seeds, cases = DESIGNS[batch]
    controllers = (CANDIDATE,) if batch in SINGLE_ARM else PAIRS
    return [(seed, case, controller)
            for case in cases for seed in seeds for controller in controllers]


def trial_name(seed, case, controller):
    return f'{case}_{seed}_{controller}'


def run(trial, batch):
    import mujoco
    seed, case, controller = trial
    folder, result = integrated_run(mujoco, 'noise_delay_actuator', seed,
                                    takeoff_controller=controller, stress=case,
                                    shutdown_profile=shutdown_for(batch), pickup_profile=pickup_for(batch))
    return {'种子': seed, '工况': case, '控制器': controller,
            '目录': folder.relative_to(ROOT).as_posix(), '通过': result['通过'],
            '异常': result['异常']}


def main():
    parser = argparse.ArgumentParser(description='固定队形与动态预览配对、停机回查及联合扰动独立验证')
    parser.add_argument('batch', choices=DESIGNS)
    parser.add_argument('output', type=Path, help='本批次全新的索引目录')
    parser.add_argument('--jobs', type=int, default=1)
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error('并发数须为正')
    args.output.mkdir(parents=True, exist_ok=False)
    trials = design(args.batch)
    (args.output/'计划.json').write_text(json.dumps(trials, indent=2), encoding='utf-8')
    for key in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
        os.environ[key] = '1'
    passed = 0
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        jobs = {pool.submit(run, trial, args.batch): trial for trial in trials}
        for job in as_completed(jobs):
            result = job.result()
            text = json.dumps(result, ensure_ascii=False)
            (args.output/(trial_name(*jobs[job])+'.json')).write_text(text+'\n', encoding='utf-8')
            print(text, flush=True)
            passed += int(result['通过'])
    print(f'{passed}/{len(trials)}', flush=True)
    return 0 if passed == len(trials) else 2


if __name__ == '__main__':
    raise SystemExit(main())
