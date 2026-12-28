"""The task pinch with the controller of data/experiments/pinch_control_v1.yaml and the finger dynamics of D2.

Usage: .venv/Scripts/python.exe scripts/d2_pinch_control.py [--workers 3] [--recorded-only]
Writes reports/D2/pinch_control.json. Raw runs stay in build/d2 (not in git) and are reused.
"""

from __future__ import annotations

import argparse
import copy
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

from d2_finger_dynamics import BASE, PATCH, RAW, REPORT, prepared, run_key

from simulation.api import model_fingerprint_v1 as model_fingerprint
from simulation.tasks import (
    PoseTracker,
    build_task_model,
    load_config_v1,
    passed_without_posture,
    run_task,
)
from simulation.uncertainty import STUDY_V1, apply_factors, draws, factors, load_study, parameters

RULES = ROOT / "data" / "experiments" / "pinch_control_v1.yaml"
SCALES = (1.0, 0.3, 0.1, 0.03, 0.01, 0.003, 0.001)
SPEED_LIMIT = 1.0
DRAWS = 400
#: The index finger counts as collapsed when its PIP joint ends almost straight (deg); the target is 53 deg.
STRAIGHT_PIP = 10.0


def policy() -> dict[str, Any]:
    p = dict(yaml.safe_load(RULES.read_text(encoding="utf-8"))["policy"])
    p["target_angles_rad"] = load_config_v1("pinch")["policy"]["target_angles_rad"]
    return p


def without_contact(job: tuple[bool, float, str]) -> dict[str, Any]:
    """Posture tracking without contact pairs and without a pinch force: what the gains were chosen on."""
    new, scale, compensate = job
    cfg = copy.deepcopy(load_config_v1("pinch"))
    cfg["contact_pairs"], cfg["patches"] = [], [*BASE, PATCH] if new else [*BASE]
    pol = cfg["policy"]
    pol.update(kp_Nm_per_rad=pol["kp_Nm_per_rad"] * scale, kd_Nms_per_rad=pol["kd_Nms_per_rad"] * scale, compensate=compensate)
    m, _ = build_task_model(cfg)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    tracker, target = PoseTracker(m, pol, cfg), pol["target_angles_rad"]
    speed, error = 0.0, np.zeros(len(target))
    for _ in range(round(cfg["duration_s"] / m.opt.timestep)):
        d.ctrl[:] = tracker.control(d)
        mujoco.mj_step(m, d)
        if d.time >= 1.5:
            speed = max(speed, float(np.abs(d.qvel).max()))
            error = np.maximum(error, [abs(np.degrees(d.qpos[m.joint(j).qposadr[0]] - q)) for j, q in target.items()])
    return {"model": "new" if new else "old", "scale": scale, "compensate": compensate, "top_speed_rad_s": round(speed, 2),
            "largest_error_deg": {j: round(float(e), 1) for j, e in zip(target, error, strict=True)}}


def recorded(job: tuple[str, float | None, bool]) -> dict[str, Any]:
    variant, timestep, new_controller = job
    cfg, prep = prepared("pinch", variant, timestep)
    if new_controller:
        cfg = {**cfg, "policy": policy()}
    r = run_task(cfg, prepared=prep)
    t, late = r.column("time_s"), r.column("time_s") >= 1.5
    force = r.column("contact_normal_N")
    return {"variant": variant, "controller": "new" if new_controller else "task pinch", "timestep_s": float(prep.model.opt.timestep), "passed": passed_without_posture(r.success),
            "healthy": bool(r.success["numerically_healthy"]), "fingerprint": model_fingerprint(prep.model),
            "mean_force_N": r.metrics["pinch_force_mean_last_0p5s"], "lowest_force_N": r.metrics["pinch_force_min_last_0p5s"],
            "fingertip_distance_m": r.metrics["thumb_index_final_distance"],
            "index_final_deg": {j: round(float(np.degrees(r.column(f"q_{j}_rad")[-1])), 1)
                                for j in ("mcp2_flexion_r", "pm2_flexion_r", "md2_flexion_r")},
            "force_every_0p2s_N": [round(float(force[np.argmin(np.abs(t - x))]), 2) for x in np.arange(0, 2.01, 0.2)],
            "largest_error_deg": {j: round(float(np.degrees(np.abs(r.column(f"q_{j}_rad")[late] - q).max())), 1)
                                  for j, q in cfg["policy"]["target_angles_rad"].items()}}


def pinch_runs(runs: list[int]) -> list[tuple[float, float, bool, bool, float]]:
    cfg, prep = prepared("pinch", "new")
    cfg, study = {**cfg, "policy": policy()}, load_study(STUDY_V1)
    params, out = parameters(study), []
    for i in runs:
        f = factors(params, draws(study, params, i))

        def hook(m: mujoco.MjModel, f: dict[str, float] = f) -> None:
            apply_factors(m, params, f)
        r = run_task(cfg, prepared=prep, model_hook=hook)
        out.append((r.metrics["pinch_force_mean_last_0p5s"], r.metrics["pinch_force_min_last_0p5s"],
                    passed_without_posture(r.success), bool(r.success["numerically_healthy"]),
                    float(np.degrees(r.column("q_pm2_flexion_r_rad")[-1]))))
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--recorded-only", action="store_true")
    args = ap.parse_args()
    study = load_study(STUDY_V1)
    with ProcessPoolExecutor(args.workers) as pool:
        rec = list(pool.map(recorded, [("new", None, True), ("new", 0.0005, True), ("old", None, True), ("pulp", None, True),
                                        ("joints", None, True), ("old", None, False), ("new", None, False)]))
        for r in rec:
            print(json.dumps(r), flush=True)
        if args.recorded_only:
            return
        free = list(pool.map(without_contact, [(False, 1.0, "passive"), (True, 1.0, "passive"), *((True, s, "spring") for s in SCALES)]))
        key = f"{run_key(study['sha256'], prepared('pinch', 'new')[1].model)} {policy()} pip"
        path = RAW / "pinch_control.npz"
        stored = None
        if path.exists():
            with np.load(path) as f:
                stored = np.array(f["runs"]) if str(f["key"]) == key else None
        if stored is None:
            chunks = [list(range(i, min(DRAWS, i + 10))) for i in range(0, DRAWS, 10)]
            stored = np.array([row for part in pool.map(pinch_runs, chunks) for row in part], dtype=float)
            RAW.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(path, runs=stored, key=np.array(key))
    steady = [r["scale"] for r in free if r["model"] == "new" and r["compensate"] == "spring" and r["top_speed_rad_s"] < SPEED_LIMIT]
    report = {"rules": yaml.safe_load(RULES.read_text(encoding="utf-8"))["id"], "patch": PATCH,
              "uncertainty_study_sha256": study["sha256"], "gain_choice_without_contact": free, "largest_steady_scale": max(steady),
              "recorded_runs": rec, "pinch_400_runs": {
                  "criteria_met_share": round(float(stored[:, 2].mean()), 4), "unhealthy": int((stored[:, 3] < 0.5).sum()),
                  "contact_lost": int((stored[:, 1] <= 0).sum()),
                  "index_pip_final_deg_p5_p50_p95": [round(float(x), 1) for x in np.percentile(stored[:, 4], [5, 50, 95])],
                  "index_pip_ends_straight": int((stored[:, 4] < STRAIGHT_PIP).sum()),
                  "criteria_met_and_not_straight": int(((stored[:, 2] > 0.5) & (stored[:, 4] >= STRAIGHT_PIP)).sum()),
                  "mean_force_N_p5_p50_p95": [round(float(x), 2) for x in np.percentile(stored[:, 0], [5, 50, 95])]}}
    REPORT.mkdir(parents=True, exist_ok=True)
    (REPORT / "pinch_control.json").write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(report["pinch_400_runs"]), max(steady))


if __name__ == "__main__":
    main()
