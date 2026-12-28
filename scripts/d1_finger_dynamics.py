"""Effect of patch finger_dynamics_v1 on pinch and on all tasks (rules: data/experiments/finger_dynamics_v1.yaml).

Four variants: the old values, only the new inertias, only the new damping, and both. The 400 pinch runs use the seed
and the draws of N3, so that each run can be compared with the same run under the old values.

Usage: .venv/Scripts/python.exe scripts/d1_finger_dynamics.py [--workers 3]
Writes reports/D1/finger_dynamics.json. Raw pinch runs stay in build/d1 (not in git).
"""

from __future__ import annotations

import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from simulation.api import model_fingerprint_v1 as model_fingerprint
from simulation.patches import REFERENCE_V1
from simulation.tasks import (
    TASK_DIR,
    PreparedTask,
    TaskResult,
    load_config_v1,
    passed_without_posture,
    prepare_task,
    run_task,
)
from simulation.uncertainty import (
    BODY_SIZE,
    STUDY_V1,
    apply_factors,
    draws,
    factors,
    load_study,
    parameters,
)

PATCH = "finger_dynamics_v1"
RULES = ROOT / "data" / "experiments" / f"{PATCH}.yaml"
RAW, REPORT = ROOT / "build" / "d1", ROOT / "reports" / "D1"
BASE = REFERENCE_V1
VARIANTS = ("old", "inertia_only", "damping_only", "both")
#: MuJoCo direct solref (-1/s^2, -1/s) of the follow-up: about 8 times stiffer than the default, but NOT a stiffness in N/m
#: and still dependent on the mass of the bodies (corrected in D2). Second value: how many of the 400 draws it repeats.
STIFFER_CONTACT, CONTACT_RUNS = (2.0e4, 200.0), 100
CONTACT_TASKS = ("pinch", "power_grip_proxy")
FINGER_JOINTS = [f"{k}{d}_flexion_r" for d in (2, 3, 4, 5) for k in ("mcp", "pm", "md")]
_cache: dict[tuple[str, str, float], tuple[dict[str, Any], PreparedTask]] = {}


def prepared(task: str, variant: str, timestep: float) -> tuple[dict[str, Any], PreparedTask]:
    """The task with one variant's values. Damping enters no derived quantity, so it can be swapped after compiling."""
    key = (task, variant, timestep)
    if key not in _cache:
        cfg = load_config_v1(task)
        new_inertia = variant in ("inertia_only", "both")
        cfg["patches"] = [*BASE, PATCH] if new_inertia else list(BASE)
        prep = prepare_task(cfg, timestep)
        if variant in ("inertia_only", "damping_only"):
            other = prepare_task({**cfg, "patches": list(BASE) if new_inertia else [*BASE, PATCH]}, timestep)
            prep.model.dof_damping[:] = other.model.dof_damping
        _cache[key] = (cfg, prep)
    return _cache[key]


def set_armature(m: mujoco.MjModel, value: float) -> None:
    m.dof_armature[:] = value
    mujoco.mj_setConst(m, mujoco.MjData(m))


def simulate(job: tuple[str, str, float, float | None]) -> dict[str, Any]:
    task, variant, timestep, armature = job
    cfg, prep = prepared(task, variant, timestep)
    hook = None if armature is None else (lambda m: set_armature(m, armature))
    res = run_task(cfg, prepared=prep, model_hook=hook)
    return {"job": job, "q": np.column_stack([res.column(f"q_{prep.model.joint(j).name}_rad") for j in range(prep.model.njnt)]),
            "joints": [prep.model.joint(j).name for j in range(prep.model.njnt)], "time": res.column("time_s"),
            "metrics": res.metrics, "passed": passed_without_posture(res.success), "healthy": bool(res.success["numerically_healthy"]),
            "checks": [{k: c[k] for k in ("metric", "op", "value", "observed", "passed")} for c in res.success["checks"]],
            "fingerprint": model_fingerprint(prep.model)}


def pinch_run(variant: str, z: dict[str, float]) -> tuple[float, float, bool, bool]:
    cfg, prep = prepared("pinch", variant, 0.002)
    params = parameters(load_study(STUDY_V1))
    f = factors(params, z)
    res: TaskResult = run_task(cfg, prepared=prep, model_hook=lambda m: apply_factors(m, params, f))
    return (res.metrics["pinch_force_mean_last_0p5s"], res.metrics["pinch_force_min_last_0p5s"],
            passed_without_posture(res.success), bool(res.success["numerically_healthy"]))


def _pinch_chunk(variant: str, runs: list[int]) -> list[tuple[float, float, bool, bool]]:
    study = load_study(STUDY_V1)
    params = parameters(study)
    return [pinch_run(variant, draws(study, params, i)) for i in runs]


def stored_runs(pool: ProcessPoolExecutor, name: str, work: Any, variant: str, n: int, key: str) -> np.ndarray:
    """One row per run (``work`` gives the columns). Kept in build/d1 while rules and model stay the same."""
    path = RAW / f"{name}_{variant}.npz"
    if path.exists():
        with np.load(path) as f:
            if str(f["key"]) == key:
                return np.array(f["runs"])
    chunks = [list(range(i, min(n, i + 20))) for i in range(0, n, 20)]
    out = np.array([row for part in pool.map(work, [variant] * len(chunks), chunks) for row in part], dtype=float)
    RAW.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, runs=out, key=np.array(key))
    return out


def _contact_chunk(variant: str, runs: list[int]) -> list[tuple[float, bool]]:
    """The N3 draws again, with a contact stiffness and damping that do not depend on the finger's mass."""
    cfg, prep = prepared("pinch", variant, 0.002)
    study = load_study(STUDY_V1)
    params = parameters(study)
    out = []
    for i in runs:
        f = factors(params, draws(study, params, i))

        def hook(m: mujoco.MjModel, f: dict[str, float] = f) -> None:
            apply_factors(m, params, f)
            m.pair_solref[:] = [-STIFFER_CONTACT[0], -STIFFER_CONTACT[1]]
        res = run_task(cfg, prepared=prep, model_hook=hook)
        out.append((float(res.metrics["pinch_force_mean_last_0p5s"]), passed_without_posture(res.success)))
    return out


def half_time(t: np.ndarray, q: np.ndarray) -> float:
    """Time at which a joint has first covered half of its way to its final angle (linear between samples)."""
    share = (q - q[0]) / (q[-1] - q[0])
    k = int(np.argmax(share >= 0.5))
    return float(t[k - 1] + (0.5 - share[k - 1]) / (share[k] - share[k - 1]) * (t[k] - t[k - 1])) if k else float(t[0])


def movement(run: dict[str, Any]) -> dict[str, Any]:
    t, out = run["time"], {}
    for j in FINGER_JOINTS:
        q = run["q"][:, run["joints"].index(j)]
        out[j] = {"half_way_s": round(half_time(t, q), 3), "final_deg": round(float(np.degrees(q[-1])), 1),
                  "peak_speed_deg_s": round(float(np.degrees(np.abs(np.gradient(q, t)).max())))}
    return out


def largest_difference(a: dict[str, Any], b: dict[str, Any]) -> tuple[float, str, float]:
    d = np.degrees(np.abs(a["q"] - b["q"]))
    t, j = np.unravel_index(int(np.argmax(d)), d.shape)
    return round(float(d[t, j]), 2), a["joints"][j], round(float(a["time"][t]), 2)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--workers", type=int, default=3)
    args = ap.parse_args()
    rules = yaml.safe_load(RULES.read_text(encoding="utf-8"))
    study = load_study(STUDY_V1)
    params = parameters(study)
    names = sorted(p.stem for p in TASK_DIR.glob("*.yaml"))
    REPORT.mkdir(parents=True, exist_ok=True)
    jobs: list[tuple[str, str, float, float | None]] = [(t, v, 0.002, None) for t in names for v in VARIANTS]
    jobs += [(t, v, 0.001, None) for t in names for v in ("old", "both")]
    jobs += [(t, "both", 0.0005, a) for t in ("hand_closing", "pinch") for a in (1e-4, 1e-5)]
    with ProcessPoolExecutor(args.workers) as pool:
        runs = {r["job"]: r for r in pool.map(simulate, jobs)}
        print("tasks done", flush=True)
        n = int(study["runs"])
        pinch: dict[str, np.ndarray] = {}
        key: dict[str, str] = {}
        for v in VARIANTS:
            key[v] = f"{study['sha256']} {runs[('pinch', v, 0.002, None)]['fingerprint']}"
            pinch[v] = stored_runs(pool, "pinch", _pinch_chunk, v, n, key[v])
            print("pinch", v, "criteria met", pinch[v][:, 2].mean(), "median force", np.median(pinch[v][:, 0]), flush=True)
        sizes = [-2.0, -1.0, 0.0, 0.5, 1.0, 2.0]
        zero = {p.id: 0.0 for p in params}
        # Not part of the rules: run after the pinch result was seen, to explain it.
        contact = {v: stored_runs(pool, "contact", _contact_chunk, v, CONTACT_RUNS, f"{key[v]} {STIFFER_CONTACT}")
                   for v in VARIANTS}
        print("contact check done", flush=True)
        sweep = {v: list(pool.map(pinch_run, [v] * len(sizes), [{BODY_SIZE: s, **zero} for s in sizes])) for v in ("old", "both")}
    tasks: dict[str, Any] = {}
    for t in names:
        row: dict[str, Any] = {v: {"passed": runs[(t, v, 0.002, None)]["passed"], "healthy": runs[(t, v, 0.002, None)]["healthy"],
                                   "checks": runs[(t, v, 0.002, None)]["checks"]} for v in VARIANTS}
        for v in ("old", "both"):
            coarse, fine = runs[(t, v, 0.002, None)], runs[(t, v, 0.001, None)]
            deg, joint, at = largest_difference(coarse, fine)
            row[v]["at_1ms"] = {"passed": fine["passed"], "healthy": fine["healthy"], "largest_angle_change_deg": deg,
                                "joint": joint, "at_s": at}
        deg, joint, at = largest_difference(runs[(t, "old", 0.002, None)], runs[(t, "both", 0.002, None)])
        row["largest_angle_change_old_to_both"] = {"deg": deg, "joint": joint, "at_s": at}
        tasks[t] = row
    healthy = all(tasks[t]["both"]["healthy"] and tasks[t]["both"]["at_1ms"]["healthy"] for t in names)
    steps = {t: tasks[t]["both"]["at_1ms"]["passed"] == tasks[t]["both"]["passed"]
             and (t in CONTACT_TASKS or tasks[t]["both"]["at_1ms"]["largest_angle_change_deg"]
                  <= max(2.0, tasks[t]["old"]["at_1ms"]["largest_angle_change_deg"])) for t in names}
    lost = [t for t in names if tasks[t]["old"]["passed"] and not tasks[t]["both"]["passed"]]
    met = {v: pinch[v][:, 2] > 0.5 for v in VARIANTS}
    closing = {v: movement(runs[("hand_closing", v, 0.002, None)]) for v in VARIANTS}
    rest = {v: runs[("rest_neutral", v, 0.002, None)] for v in ("old", "both")}
    arm: dict[str, Any] = {}
    for t in ("hand_closing", "pinch"):
        a, b = runs[(t, "both", 0.0005, 1e-4)], runs[(t, "both", 0.0005, 1e-5)]
        deg, joint, at = largest_difference(a, b)
        arm[t] = {"healthy": [a["healthy"], b["healthy"]], "passed": [a["passed"], b["passed"]],
                  "largest_angle_change_deg": deg, "joint": joint, "at_s": at}
        if t == "pinch":
            arm[t]["mean_force_N"] = [r["metrics"]["pinch_force_mean_last_0p5s"] for r in (a, b)]
        else:
            arm[t]["largest_half_way_change_s"] = round(max(abs(movement(a)[j]["half_way_s"] - movement(b)[j]["half_way_s"])
                                                            for j in FINGER_JOINTS), 4)
    report = {
        "rules": rules["id"], "patch": PATCH, "uncertainty_study_sha256": study["sha256"], "seed": study["seed"],
        "fingerprints": {v: runs[("pinch", v, 0.002, None)]["fingerprint"] for v in ("old", "both")},
        "adoption": {"1_healthy": healthy, "2_timestep": all(steps.values()), "2_by_task": steps,
                     "4_tasks_that_no_longer_pass": lost, "adopt": healthy and all(steps.values()) and not lost},
        "pinch_400_runs": {v: {"criteria_met_share": round(float(met[v].mean()), 4), "unhealthy": int((pinch[v][:, 3] < 0.5).sum()),
                               "contact_lost": int((pinch[v][:, 1] <= 0).sum()),
                               "mean_force_N_p5_p50_p95": [round(float(x), 2) for x in np.percentile(pinch[v][:, 0], [5, 50, 95])],
                               "only_old_met": int((met["old"] & ~met[v]).sum()), "only_this_met": int((~met["old"] & met[v]).sum())}
                           for v in VARIANTS},
        "pinch_body_size_only": {v: [{"body_size_sd": s, "mean_force_N": round(r[0], 2), "lowest_force_N": round(r[1], 2), "met": r[2]}
                                     for s, r in zip(sizes, sweep[v], strict=True)] for v in sweep},
        "pinch_contact_follow_up": {
            "note": "Run after the main results were seen, to explain them. The contact setting is a numerical test value from "
                    "scripts/fix_grip_checks.py. It is stiffer than the default, still depends on mass, and is not measured tissue.",
            "stiffer_contact_minus_solref": list(STIFFER_CONTACT), "runs": CONTACT_RUNS,
            "criteria_met_share": {v: {"default_contact": round(float(met[v][:CONTACT_RUNS].mean()), 4),
                                       "stiffer_contact": round(float(contact[v][:, 1].mean()), 4)} for v in VARIANTS},
            "median_force_N": {v: {"default_contact": round(float(np.median(pinch[v][:CONTACT_RUNS, 0])), 2),
                                   "stiffer_contact": round(float(np.median(contact[v][:, 0])), 2)} for v in VARIANTS}},
        "rest_neutral_final_deg": {v: {j: round(float(np.degrees(rest[v]["q"][-1, rest[v]["joints"].index(j)])), 1)
                                       for j in FINGER_JOINTS} for v in rest},
        "hand_closing": closing, "armature_1e-4_against_1e-5_at_0p5ms": arm, "tasks": tasks}
    (REPORT / "finger_dynamics.json").write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(report["adoption"]), json.dumps(arm), sep="\n")


if __name__ == "__main__":
    main()
