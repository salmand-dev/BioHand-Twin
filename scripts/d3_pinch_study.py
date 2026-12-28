"""Pinch with the posture criterion, and all tasks, at a step of 0.5 ms (D3).

Rules: data/experiments/finger_collapse_v1.yaml. The pinch runs use the seed and draws of N3, D1 and D2.

Usage: .venv/Scripts/python.exe scripts/d3_pinch_study.py [--workers 3] [--only VARIANT ...] [--limit N]
Writes reports/D3/pinch_study.json. Raw pinch runs stay in build/d3 (not in git) and are reused.
``--only`` and ``--limit`` just fill or time the raw runs and write no report.
"""

from __future__ import annotations

import argparse
import copy
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from d1_finger_dynamics import CONTACT_TASKS, largest_difference
from d2_finger_dynamics import BASE, PATCH, run_key
from d2_pinch_control import policy

from simulation.api import model_fingerprint_v1 as model_fingerprint
from simulation.contact import apply_pulp_contact
from simulation.tasks import (
    TASK_DIR,
    PreparedTask,
    load_config_v1,
    passed_without_posture,
    prepare_task,
    run_task,
)
from simulation.uncertainty import STUDY_V1, apply_factors, draws, factors, load_study, parameters

STEP_PATCH = "finger_timestep_v1"
RULES = ROOT / "data" / "experiments" / "finger_collapse_v1.yaml"
RAW, REPORT = ROOT / "build" / "d3", ROOT / "reports" / "D3"
PYRAMIDAL, ELLIPTIC = int(mujoco.mjtCone.mjCONE_PYRAMIDAL), int(mujoco.mjtCone.mjCONE_ELLIPTIC)
#: variant -> friction cone and impratio; None: the reference model with the task's own controller
VARIANTS: dict[str, tuple[int, float] | None] = {
    "reference": None, "new": (PYRAMIDAL, 1.0), "less_creep_pyramidal_100": (PYRAMIDAL, 100.0),
    "less_creep_elliptic_10": (ELLIPTIC, 10.0), "less_creep_elliptic_100": (ELLIPTIC, 100.0),
    "less_creep_elliptic_1000": (ELLIPTIC, 1000.0)}
#: added after the first results: changes of the controller, named by the end of the variant's name
CONTROLLERS = {"_2ms": {"control_dt_s": 0.002}, "_effort": {"lambda": 1e-4}, "_fast": {"control_dt_s": 0.002, "lambda": 1e-4}}
FIRST_DRAWS = 9     # used to find the third cause
VARIANTS |= {f"{v}_fast": c for v, c in VARIANTS.items() if c is not None}
VARIANTS |= {f"less_creep_elliptic_1000{end}": VARIANTS["less_creep_elliptic_1000"] for end in ("_2ms", "_effort")}
#: variants whose results must agree before one of them counts as a solution
NEIGHBOURS = {"new": ["less_creep_pyramidal_100"], "less_creep_pyramidal_100": ["new"], "less_creep_elliptic_10": ["less_creep_elliptic_100"],
              "less_creep_elliptic_100": ["less_creep_elliptic_10", "less_creep_elliptic_1000"], "less_creep_elliptic_1000": ["less_creep_elliptic_100"]}
NEIGHBOURS |= {f"{v}_fast": [f"{n}_fast" for n in near] for v, near in NEIGHBOURS.items()}
COLUMNS = ("mean_force_N", "lowest_force_N", "posture_error_deg", "worst_joint", "force_met", "both_met", "healthy")
LIMIT_DEG = 2.0
_cache: dict[tuple[str, str, float | None], tuple[dict[str, Any], PreparedTask]] = {}


def prepared(task: str, variant: str, timestep: float | None = None) -> tuple[dict[str, Any], PreparedTask]:
    """Task and model. Every variant but ``reference`` has the finger values of D2, the measured pulp and 0.5 ms."""
    key = (task, variant, timestep)
    if key not in _cache:
        cfg, contact = load_config_v1(task), VARIANTS[variant]
        cfg["patches"] = [*BASE] if contact is None else [*BASE, PATCH, STEP_PATCH]
        prep = prepare_task(cfg, timestep)
        if contact is not None:
            apply_pulp_contact(prep.model)
            prep.model.opt.cone, prep.model.opt.impratio = contact
            if task == "pinch":
                cfg = {**cfg, "policy": {**policy(), **next((c for end, c in CONTROLLERS.items() if variant.endswith(end)), {})}}
        _cache[key] = (cfg, prep)
    return _cache[key]


def study_key(variant: str) -> str:
    cfg, prep = prepared("pinch", variant)
    o = prep.model.opt
    return f"{run_key(load_study(STUDY_V1)['sha256'], prep.model)} {o.timestep} {o.cone} {o.impratio} {cfg['policy']} {cfg['success']}"


def pinch_runs(job: tuple[str, list[int]]) -> list[tuple[float, ...]]:
    variant, runs = job
    cfg, prep = prepared("pinch", variant)
    study, target = load_study(STUDY_V1), cfg["policy"]["target_angles_rad"]
    params, out = parameters(study), []
    for i in runs:
        f = factors(params, draws(study, params, i))

        def hook(m: mujoco.MjModel, f: dict[str, float] = f) -> None:
            apply_factors(m, params, f)
        r = run_task(cfg, prepared=prep, model_hook=hook)
        late = r.column("time_s") >= 1.5
        errors = [float(np.degrees(np.abs(r.column(f"q_{j}_rad")[late] - q).max())) for j, q in target.items()]
        out.append((r.metrics["pinch_force_mean_last_0p5s"], r.metrics["pinch_force_min_last_0p5s"], max(errors),
                    float(np.argmax(errors)), float(passed_without_posture(r.success)), float(r.success["all_passed"]),
                    float(r.success["numerically_healthy"])))
    return out


def stored(pool: ProcessPoolExecutor, variant: str, n: int) -> np.ndarray:
    """Runs 0 to n - 1, from build/d3 where they exist."""
    path, key = RAW / f"pinch_{variant}.npz", study_key(variant)
    have = np.zeros((0, len(COLUMNS)))
    if path.exists():
        with np.load(path) as f:
            if str(f["key"]) == key:
                have = np.array(f["runs"])
    RAW.mkdir(parents=True, exist_ok=True)
    while len(have) < n:     # saved every 60 runs, so that a stopped study can go on
        start, stop = len(have), min(n, len(have) + 60)
        jobs = [(variant, list(range(i, min(stop, i + 5)))) for i in range(start, stop, 5)]
        have = np.vstack([have, [row for part in pool.map(pinch_runs, jobs) for row in part]])
        np.savez_compressed(path, runs=have, key=np.array(key))
    return have[:n]


def simulate(job: tuple[str, str, float | None, bool]) -> dict[str, Any]:
    """One recorded run. ``own``: pinch with the controller of the task file."""
    task, variant, timestep, own = job
    cfg, prep = prepared(task, variant, timestep)
    if own:
        cfg = {**cfg, "policy": load_config_v1(task)["policy"]}
    r = run_task(cfg, prepared=prep)
    joints = [prep.model.joint(j).name for j in range(prep.model.njnt)]
    return {"job": job, "q": np.column_stack([r.column(f"q_{j}_rad") for j in joints]), "joints": joints, "time": r.column("time_s"),
            "passed": bool(r.success["all_passed"]), "healthy": bool(r.success["numerically_healthy"]),
            "checks": [{k: c[k] for k in ("metric", "op", "value", "observed", "passed")} for c in r.success["checks"]],
            "timestep_s": float(prep.model.opt.timestep), "fingerprint": model_fingerprint(prep.model)}


def summary(runs: np.ndarray, reference: np.ndarray, joints: list[str]) -> dict[str, Any]:
    c = {name: runs[:, i] for i, name in enumerate(COLUMNS)}
    off = c["posture_error_deg"] > np.degrees(0.35)
    worst = [joints[int(j)] for j in c["worst_joint"][off]]
    share = {k: round(float(v), 4) for k, v in (("both_met", c["both_met"].mean()), ("force_met", c["force_met"].mean()), ("posture_met", (~off).mean()))}
    same = reference[: len(runs), COLUMNS.index("both_met")] > 0.5
    return {"runs": len(runs), "share": share, "both_met_share_without_first_draws": round(float(c["both_met"][FIRST_DRAWS:].mean()), 4) if len(runs) > FIRST_DRAWS else None, "both_met_only_here": int((~same & (c["both_met"] > 0.5)).sum()),
            "both_met_only_in_reference": int((same & (c["both_met"] < 0.5)).sum()), "unhealthy": int((c["healthy"] < 0.5).sum()),
            "contact_lost": int((c["lowest_force_N"] <= 0).sum()), "worst_run_deg": round(float(c["posture_error_deg"].max()), 1),
            "mean_force_N_p5_p50_p95": [round(float(x), 2) for x in np.percentile(c["mean_force_N"], [5, 50, 95])],
            "posture_error_deg_p5_p50_p95": [round(float(x), 1) for x in np.percentile(c["posture_error_deg"], [5, 50, 95])],
            "worst_joint_when_off": {j: worst.count(j) for j in sorted(set(worst), key=worst.count, reverse=True)},
            "both_met_share_by_limit_deg": {str(d): round(float(((c["force_met"] > 0.5) & (c["posture_error_deg"] <= d)).mean()), 4) for d in (10, 15, 20, 25, 30, 39)}}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--only", nargs="*", default=None, choices=list(VARIANTS))
    ap.add_argument("--limit", type=int, default=None)
    args = ap.parse_args()
    rules = yaml.safe_load(RULES.read_text(encoding="utf-8"))
    planned = {**rules["pinch_runs"]["variants"], **rules["added_after_the_first_results"]["variants"]}
    counts = {v: planned[v]["runs"] for v in VARIANTS}
    names = sorted(p.stem for p in TASK_DIR.glob("*.yaml"))
    with ProcessPoolExecutor(args.workers) as pool:
        pinch = {}
        for v in args.only or VARIANTS:
            t0 = time.perf_counter()
            pinch[v] = stored(pool, v, min(counts[v], args.limit or counts[v]))
            print(v, len(pinch[v]), "force and posture", pinch[v][:, 5].mean(), "force", pinch[v][:, 4].mean(), f"{time.perf_counter() - t0:.0f} s", flush=True)
        if args.only or args.limit:
            return
        jobs: list[tuple[str, str, float | None, bool]] = [(t, v, None, False) for t in names for v in ("reference", "new")]
        jobs += [(t, "new", 0.00025, False) for t in names] + [("pinch", "new", None, True)]
        jobs += [("pinch", v, None, False) for v in VARIANTS if v not in ("reference", "new")]
        runs = {r["job"]: r for r in pool.map(simulate, jobs)}

    def verdict(r: dict[str, Any]) -> dict[str, Any]:
        return {k: r[k] for k in ("passed", "healthy", "timestep_s", "checks")}
    tasks: dict[str, Any] = {}
    for t in names:
        ref, new, fine = (runs[(t, v, dt, False)] for v, dt in (("reference", None), ("new", None), ("new", 0.00025)))
        deg, joint, at = largest_difference(new, fine)
        tasks[t] = {"reference": verdict(ref), "new": verdict(new), "new_at_0p25ms": verdict(fine), "contact": t in CONTACT_TASKS,
                    "0p5ms_against_0p25ms": {"largest_angle_change_deg": deg, "joint": joint, "at_s": at}}
    free = [t for t in names if t not in CONTACT_TASKS]
    both = {v: float(pinch[v][:, 5].mean()) for v in VARIANTS}
    solved = [v for v, near in NEIGHBOURS.items() if both[v] >= 0.9 and all(abs(both[v] - both[n]) <= 0.1 + 1e-9 for n in near)]
    joints = list(load_config_v1("pinch")["policy"]["target_angles_rad"])
    report = {"rules": rules["id"], "patches": [PATCH, STEP_PATCH], "seed": load_study(STUDY_V1)["seed"], "uncertainty_study_sha256": load_study(STUDY_V1)["sha256"],
              "fingerprints": {v: runs[("pinch", v, None, False)]["fingerprint"] for v in ("reference", "new")},
              "result": {"timestep": all(tasks[t]["0p5ms_against_0p25ms"]["largest_angle_change_deg"] <= LIMIT_DEG for t in free)
                         and all(tasks[t]["new"]["passed"] == tasks[t]["new_at_0p25ms"]["passed"] for t in names),
                         "largest_change_without_contact_deg": max(tasks[t]["0p5ms_against_0p25ms"]["largest_angle_change_deg"] for t in free),
                         "pinch_solved_by": solved, "neighbours": NEIGHBOURS},
              "pinch": {v: summary(pinch[v], pinch["reference"], joints) for v in VARIANTS},
              "pinch_recorded": {**{v: verdict(runs[("pinch", v, None, False)]) for v in VARIANTS},
                                 "new_with_the_controller_of_the_task": verdict(runs[("pinch", "new", None, True)])},
              "tasks": tasks}
    REPORT.mkdir(parents=True, exist_ok=True)
    (REPORT / "pinch_study.json").write_text(json.dumps(copy.deepcopy(report), indent=1) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(report["result"]))
    print({t: (tasks[t]["reference"]["passed"], tasks[t]["new"]["passed"], tasks[t]["new_at_0p25ms"]["passed"]) for t in names})


if __name__ == "__main__":
    main()
