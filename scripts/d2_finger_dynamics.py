"""Pinch and all tasks with measured finger joint stiffness, damping and fingertip contact (patch finger_dynamics_v2).

Rules: data/experiments/finger_dynamics_v2.yaml. The pinch runs use the seed and draws of N3, so each run can be compared
with the same run under the old values.

Usage: .venv/Scripts/python.exe scripts/d2_finger_dynamics.py [--workers 3]
Writes reports/D2/finger_dynamics.json. Raw pinch runs stay in build/d2 (not in git) and are reused.
"""

from __future__ import annotations

import argparse
import hashlib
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
sys.path.insert(0, str(ROOT / "scripts"))

from d1_finger_dynamics import CONTACT_TASKS, FINGER_JOINTS, largest_difference, movement

from simulation.api import model_fingerprint_v1 as model_fingerprint
from simulation.contact import apply_pulp_contact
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
from simulation.uncertainty import STUDY_V1, apply_factors, draws, factors, load_study, parameters

PATCH = "finger_dynamics_v2"
RULES = ROOT / "data" / "experiments" / f"{PATCH}.yaml"
SOURCE = ROOT / "data" / "sources" / "finger_passive_dynamics.yaml"
RAW, REPORT = ROOT / "build" / "d2", ROOT / "reports" / "D2"
BASE = REFERENCE_V1
VARIANTS = ("old", "joints", "pulp", "new", "kamper", "pulp_new_inertia")
#: pulp_new_inertia is not in the rules. It was added after the results: old values and pulp contact, but the inertias of
#: D1. It shows whether inertia matters for pinch once the contact does not depend on mass (correction of D1).
RUNS = {"old": 400, "new": 400, "joints": 100, "pulp": 100, "kamper": 100, "pulp_new_inertia": 100}
SMALL_STEP = ("pulp", "pulp_new_inertia")
LIMIT_DEG = 2.0
_cache: dict[tuple[str, str, float | None], tuple[dict[str, Any], PreparedTask]] = {}


def use_kamper(m: mujoco.MjModel) -> None:
    """kamper2001 for MCP, PIP and DIP flexion: damping, stiffness at the neutral angle, neutral angle."""
    rows = yaml.safe_load(SOURCE.read_text(encoding="utf-8"))["kamper2001_index"]
    for d in (2, 3, 4, 5):
        for joint, key in ((f"mcp{d}_flexion_r", "mcp"), (f"pm{d}_flexion_r", "pip"), (f"md{d}_flexion_r", "dip")):
            row, j = rows[key], m.joint(joint).id
            neutral = row["neutral_rad"] if row["neutral_rad"] is not None else rows["pip"]["neutral_rad"]
            q = neutral if key != "dip" else 0.0     # the DIP stiffness is a function of (DIP - PIP), zero at neutral
            m.jnt_stiffness[j] = row["a"] * q * q + row["b"] * q + row["c"]
            m.dof_damping[m.jnt_dofadr[j]] = row["damping_Nms_per_rad"]
            m.qpos_spring[m.jnt_qposadr[j]] = neutral


def prepared(task: str, variant: str, timestep: float | None = None) -> tuple[dict[str, Any], PreparedTask]:
    key = (task, variant, timestep)
    if key not in _cache:
        cfg = load_config_v1(task)
        cfg["patches"] = {"old": [*BASE], "pulp": [*BASE], "pulp_new_inertia": [*BASE, "finger_dynamics_v1"]}.get(variant, [*BASE, PATCH])
        # the measured pulp needs the smaller step
        prep = prepare_task(cfg, 0.001 if variant in SMALL_STEP and timestep is None else timestep)
        if variant == "pulp_new_inertia":
            prep.model.dof_damping[:] = prepared(task, "old")[1].model.dof_damping
        if variant == "kamper":
            use_kamper(prep.model)
        if variant not in ("old", "joints"):
            apply_pulp_contact(prep.model)
        _cache[key] = (cfg, prep)
    return _cache[key]


def run_key(sha: str, m: mujoco.MjModel) -> str:
    """Identity of stored runs. The fingerprint of version 1 leaves out springs and contact settings, so they are added here."""
    h = hashlib.sha256()
    for values in (m.jnt_stiffness, m.qpos_spring, m.pair_solref, m.pair_solimp, m.pair_geom1, m.pair_geom2):
        h.update(np.ascontiguousarray(values).tobytes())
    return f"{sha} {model_fingerprint(m)} {h.hexdigest()}"


def simulate(job: tuple[str, str, float | None, float | None]) -> dict[str, Any]:
    task, variant, timestep, armature = job
    cfg, prep = prepared(task, variant, timestep)

    def hook(m: mujoco.MjModel) -> None:
        for j in range(m.njnt):
            dof = m.jnt_dofadr[j]
            if m.dof_armature[dof] < 1e-5:
                m.dof_armature[dof] = armature
        mujoco.mj_setConst(m, mujoco.MjData(m))
    res = run_task(cfg, prepared=prep, model_hook=None if armature is None else hook)
    joints = [prep.model.joint(j).name for j in range(prep.model.njnt)]
    return {"job": job, "q": np.column_stack([res.column(f"q_{j}_rad") for j in joints]), "joints": joints,
            "time": res.column("time_s"), "metrics": res.metrics, "passed": passed_without_posture(res.success),
            "healthy": bool(res.success["numerically_healthy"]),
            "checks": [{k: c[k] for k in ("metric", "op", "value", "observed", "passed")} for c in res.success["checks"] if not c.get("posture")],
            "over_limit": over_limit(prep.model, res), "fingerprint": model_fingerprint(prep.model),
            "run_key": run_key(load_study(STUDY_V1)["sha256"], prep.model)}


def over_limit(m: mujoco.MjModel, res: TaskResult) -> dict[str, Any]:
    """The finger joint that goes furthest beyond its range in the recorded samples (deg)."""
    worst = ("", 0.0)
    for joint in yaml.safe_load(SOURCE.read_text(encoding="utf-8"))["joints"]:
        q, (low, high) = res.column(f"q_{joint}_rad"), m.jnt_range[m.joint(joint).id]
        deg = float(np.degrees(max((q - high).max(), (low - q).max())))
        worst = max(worst, (joint, deg), key=lambda x: x[1])
    return {"joint": worst[0], "deg": round(worst[1], 2)}


def pinch_runs(job: tuple[str, list[int]]) -> list[tuple[float, float, bool, bool]]:
    variant, runs = job
    cfg, prep = prepared("pinch", variant)
    study = load_study(STUDY_V1)
    params, out = parameters(study), []
    for i in runs:
        f = factors(params, draws(study, params, i))

        def hook(m: mujoco.MjModel, f: dict[str, float] = f) -> None:
            apply_factors(m, params, f)
        r = run_task(cfg, prepared=prep, model_hook=hook)
        out.append((r.metrics["pinch_force_mean_last_0p5s"], r.metrics["pinch_force_min_last_0p5s"],
                    passed_without_posture(r.success), bool(r.success["numerically_healthy"])))
    return out


def stored_pinch(pool: ProcessPoolExecutor, variant: str, key: str) -> np.ndarray:
    path, n = RAW / f"pinch_{variant}.npz", RUNS[variant]
    if path.exists():
        with np.load(path) as f:
            if str(f["key"]) == key and len(f["runs"]) == n:
                return np.array(f["runs"])
    jobs = [(variant, list(range(i, min(n, i + 10)))) for i in range(0, n, 10)]
    out = np.array([row for part in pool.map(pinch_runs, jobs) for row in part], dtype=float)
    RAW.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, runs=out, key=np.array(key))
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--workers", type=int, default=3)
    args = ap.parse_args()
    rules, study = yaml.safe_load(RULES.read_text(encoding="utf-8")), load_study(STUDY_V1)
    names = sorted(p.stem for p in TASK_DIR.glob("*.yaml"))
    free = [t for t in names if t not in CONTACT_TASKS]
    jobs: list[tuple[str, str, float | None, float | None]] = [(t, v, None, None) for t in names for v in ("old", "new")]
    jobs += [("pinch", v, None, None) for v in ("joints", "pulp", "kamper", "pulp_new_inertia")]
    jobs += [(t, "kamper", None, None) for t in ("rest_neutral", "hand_closing")]
    jobs += [(t, "new", 0.0005, None) for t in names] + [(t, "new", 0.00025, a) for t in free for a in (1e-6, 1e-7)]
    with ProcessPoolExecutor(args.workers) as pool:
        runs = {r["job"]: r for r in pool.map(simulate, jobs)}
        print("tasks done", {t: runs[(t, "new", None, None)]["passed"] for t in names}, flush=True)
        pinch: dict[str, np.ndarray] = {}
        for v in ("old", "new", "joints", "pulp", "kamper", "pulp_new_inertia"):
            pinch[v] = stored_pinch(pool, v, runs[("pinch", v, None, None)]["run_key"])
            print("pinch", v, "criteria met", pinch[v][:, 2].mean(), "median force", np.median(pinch[v][:, 0]), flush=True)
    tasks: dict[str, Any] = {}
    for t in names:
        old, new, fine = (runs[(t, v, dt, None)] for v, dt in (("old", None), ("new", None), ("new", 0.0005)))
        deg, joint, at = largest_difference(new, fine)
        d2, j2, a2 = largest_difference(old, new)
        tasks[t] = {**{v: {"passed": r["passed"], "healthy": r["healthy"], "checks": r["checks"], "over_limit": r["over_limit"]} for v, r in (("old", old), ("new", new))},
                    "new_at_0p5ms": {"passed": fine["passed"], "healthy": fine["healthy"], "largest_angle_change_deg": deg,
                                     "joint": joint, "at_s": at},
                    "largest_angle_change_old_to_new": {"deg": d2, "joint": j2, "at_s": a2}}
        if t in free:
            deg, joint, at = largest_difference(runs[(t, "new", 0.00025, 1e-6)], runs[(t, "new", 0.00025, 1e-7)])
            tasks[t]["armature_1e-6_against_1e-7"] = {"largest_angle_change_deg": deg, "joint": joint, "at_s": at,
                                                      "healthy": runs[(t, "new", 0.00025, 1e-7)]["healthy"]}
            # Not in the rules: added after 1 ms had failed the check, to see which step would be small enough.
            deg, joint, at = largest_difference(fine, runs[(t, "new", 0.00025, 1e-6)])
            tasks[t]["0p5ms_against_0p25ms"] = {"largest_angle_change_deg": deg, "joint": joint, "at_s": at}
    healthy = {t: tasks[t]["new"]["healthy"] and tasks[t]["new_at_0p5ms"]["healthy"] for t in names}
    steps = {t: tasks[t]["new"]["passed"] == tasks[t]["new_at_0p5ms"]["passed"]
             and (t in CONTACT_TASKS or tasks[t]["new_at_0p5ms"]["largest_angle_change_deg"] <= LIMIT_DEG) for t in names}
    lost = [t for t in names if tasks[t]["old"]["passed"] and not tasks[t]["new"]["passed"]]
    met = {v: pinch[v][:, 2] > 0.5 for v in VARIANTS}

    def summary(v: str) -> dict[str, Any]:
        n, p = RUNS[v], pinch[v]
        return {"runs": n, "criteria_met_share": round(float(met[v].mean()), 4),
                "old_share_same_draws": round(float(met["old"][:n].mean()), 4),
                "only_old_met": int((met["old"][:n] & ~met[v]).sum()), "only_this_met": int((~met["old"][:n] & met[v]).sum()),
                "unhealthy": int((p[:, 3] < 0.5).sum()), "contact_lost": int((p[:, 1] <= 0).sum()),
                "mean_force_N_p5_p50_p95": [round(float(x), 2) for x in np.percentile(p[:, 0], [5, 50, 95])]}
    rest = {v: runs[("rest_neutral", v, None, None)] for v in ("old", "new", "kamper")}
    report = {
        "rules": rules["id"], "patch": PATCH, "uncertainty_study_sha256": study["sha256"], "seed": study["seed"],
        "fingerprints": {v: runs[("pinch", v, None, None)]["fingerprint"] for v in ("old", "new")},
        "result": {"1_healthy": all(healthy.values()), "1_by_task": healthy, "2_timestep": all(steps.values()), "2_by_task": steps,
                   "4_tasks_that_no_longer_pass": lost,
                   "recommended": all(healthy.values()) and all(steps.values()) and not lost},
        "pinch": {v: summary(v) for v in VARIANTS},
        "pinch_recorded_run": {v: {"passed": runs[("pinch", v, None, None)]["passed"],
                                   "checks": runs[("pinch", v, None, None)]["checks"]} for v in VARIANTS},
        "rest_neutral": {v: {"passed": r["passed"], "fastest_joint_rad_s": r["metrics"]["final_max_abs_qvel_rad_s"],
                             "final_deg": {j: round(float(np.degrees(r["q"][-1, r["joints"].index(j)])), 1) for j in FINGER_JOINTS}}
                         for v, r in rest.items()},
        "hand_closing": {v: movement(runs[("hand_closing", v, None, None)]) for v in ("old", "new", "kamper")}, "tasks": tasks}
    REPORT.mkdir(parents=True, exist_ok=True)
    (REPORT / "finger_dynamics.json").write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(report["result"]))


if __name__ == "__main__":
    main()
