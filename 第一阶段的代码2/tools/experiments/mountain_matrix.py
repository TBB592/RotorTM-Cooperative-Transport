"""Reproduce all eight combinations plus atmosphere and held-out comparisons."""
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
from large_mountain_ground_cycle import CONDITIONS, CODE, integrated_run, new_run_directory


def run_case(case):
    import mujoco
    condition, seed, atmosphere = case
    folder, result = integrated_run(mujoco,condition,seed,takeoff_controller="formation",atmosphere=atmosphere)
    return {"目录":folder.name,**result}


def main():
    target=new_run_directory(CODE.parent/"数据","山地分离验证",publish=False)
    cases=[(c,6100,"gust") for c in CONDITIONS]
    cases.extend([("noise_delay_actuator",6100,a) for a in ("calm","vacuum")])
    cases.extend([("noise_delay_actuator",seed,"gust") for seed in (6101,91807)])
    print(target,flush=True)
    (target/"方案.json").write_text(json.dumps(cases,indent=2),encoding="utf8")
    with ProcessPoolExecutor(max_workers=3) as pool:
        jobs=[pool.submit(run_case,c) for c in cases]
        ok=True
        for i,job in enumerate(jobs):
            try:
                result=job.result()
            except Exception as exc:
                result={"通过":False,"异常":repr(exc),"方案":cases[i]}
            (target/f"{i:02d}.json").write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding="utf8")
            print(i,cases[i],result.get("目录"),result.get("起降运输流程通过"),result["通过"],result.get("异常"),flush=True)
            ok=ok and result["通过"]
    return 0 if ok else 2


if __name__=="__main__":
    raise SystemExit(main())
