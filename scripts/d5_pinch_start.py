"""D5: a gradual start of the pinch. Runs the candidates of data/experiments/pinch_start_v1.yaml and applies its rules.

Usage: .venv/Scripts/python.exe scripts/d5_pinch_start.py [--workers 3]    (about 5 minutes; finished runs are reused)
Output: reports/D5/pinch_start.json. Raw runs stay in build/d5 (not in git).
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from simulation.api import model_fingerprint_exact as model_fingerprint
from simulation.tasks import TaskResult, load_config_d4, prepare_task, run_task, target_share
from simulation.uncertainty import (
    STUDY,
    apply_factors,
    criteria_met,
    draws,
    factors,
    load_study,
    parameters,
)

RULES = ROOT / "data" / "experiments" / "pinch_start_v1.yaml"
OUT, RAW = ROOT / "reports" / "D5" / "pinch_start.json", ROOT / "build" / "d5"
INDEX = ("mcp2_flexion_r", "pm2_flexion_r", "md2_flexion_r")
FINE_DT = 0.00025
CHUNK = 10
_worker: dict[float, tuple[dict[str, Any], Any]] = {}


def pinch(reached_at_s: float) -> dict[str, Any]:
    """The pinch of D4 whose target arrives at the given time; 0: at once, as in D4."""
    cfg = copy.deepcopy(load_config_d4("pinch"))
    if reached_at_s > 0:
        cfg["policy"]["target_reached_at_s"] = reached_at_s
    return cfg


def course_error(r: TaskResult, cfg: dict[str, Any]) -> tuple[float, str, float]:
    """Largest distance (deg) of a target joint from its moving target, the joint and the time."""
    t, targets = r.column("time_s"), cfg["policy"]["target_angles_rad"]
    share = target_share(t, cfg["policy"].get("target_reached_at_s", 0.0))
    off = np.degrees(np.abs(np.stack([r.column(f"q_{j}_rad") - share * q for j, q in targets.items()], axis=1)))
    k, j = np.unravel_index(int(np.argmax(off)), off.shape)
    return float(off[k, j]), list(targets)[j], float(t[k])


def varied(job: tuple[float, list[int]]) -> list[tuple[float, float, float, float]]:
    """Per draw: verdict, course error (deg), mean force (N), posture error at the end (deg)."""
    at, runs = job
    if at not in _worker:
        cfg = pinch(at)
        _worker[at] = cfg, prepare_task(cfg)
    (cfg, prep), study = _worker[at], load_study(STUDY)
    params, out = parameters(study), []
    for i in runs:
        f = factors(params, draws(study, params, i))
        r = run_task(cfg, prepared=prep, model_hook=lambda m, f=f: apply_factors(m, params, f))
        out.append((float(criteria_met(study, r.success)), course_error(r, cfg)[0], r.metrics["pinch_force_mean_last_0p5s"],
                    float(np.degrees(r.metrics["posture_error_last_0p5s"]))))
    return out


def varied_runs(pool: ProcessPoolExecutor, at: float, n: int) -> np.ndarray:
    cfg = pinch(at)
    key = hashlib.sha256(f"{load_study(STUDY)['sha256']} {model_fingerprint(prepare_task(cfg).model)} "
                         f"{json.dumps(cfg, sort_keys=True, default=str)} {n}".encode()).hexdigest()
    path = RAW / f"pinch_{at:g}.npz"
    if path.exists():
        with np.load(path) as z:
            if str(z["key"]) == key:
                return np.array(z["runs"])
    jobs = [(at, list(range(i, min(n, i + CHUNK)))) for i in range(0, n, CHUNK)]
    runs = np.array([row for part in pool.map(varied, jobs) for row in part])
    RAW.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, runs=runs, key=np.array(key))
    return runs


def recorded(at: float) -> dict[str, Any]:
    """The run with every parameter at its mean, a repeat, and the same at 0.25 ms."""
    rules = yaml.safe_load(RULES.read_text(encoding="utf-8"))
    cfg = pinch(at)
    r, again, fine = run_task(cfg), run_task(cfg), run_task(cfg, timestep=FINE_DT)
    joints = [i for i, c in enumerate(r.columns) if c.startswith("q_") and c.endswith("_rad")]
    t, touch = r.column("time_s"), r.column("contact_normal_N") > 0
    first = float(t[touch][0]) if touch.any() else float(t[-1])
    step = np.degrees(np.abs(r.rows[:, joints] - fine.rows[:, joints])).max(axis=1)
    error, joint, when = course_error(r, cfg)
    targets = cfg["policy"]["target_angles_rad"]
    beyond = {j: round(float(np.degrees(r.column(f"q_{j}_rad").max() - targets[j])), 1) for j in INDEX}
    speed = max(float(np.abs(np.gradient(np.degrees(r.column(f"q_{j}_rad")), t)).max()) for j in INDEX)       # from frames 20 ms apart
    return {
        "target_reached_at_s": at, "passed": bool(r.success["all_passed"]), "healthy": bool(r.success["numerically_healthy"]),
        "identical_repeat": bool(np.array_equal(r.rows, again.rows)),
        "mean_force_N": round(r.metrics["pinch_force_mean_last_0p5s"], 2), "lowest_force_N": round(r.metrics["pinch_force_min_last_0p5s"], 2),
        "posture_error_deg": round(float(np.degrees(r.metrics["posture_error_last_0p5s"])), 1),
        "course_error_deg": round(error, 1), "course_error_joint": joint, "course_error_at_s": round(when, 2),
        "index_joints_beyond_target_deg": beyond, "index_highest_speed_deg_per_s": round(speed),
        "max_kinetic_energy_J": r.metrics["max_kinetic_energy_J"], "beyond_joint_limit_deg": round(float(np.degrees(r.metrics["max_limit_violation_rad"])), 2),
        "first_contact_s": round(first, 2),
        "fine_step_same_verdict": bool(fine.success["all_passed"] == r.success["all_passed"]),
        "fine_step_change_before_contact_deg": round(float(step[t <= first].max()), 3),
        "fine_step_change_deg": round(float(step.max()), 2),
        "rules": {"1_task": bool(r.success["all_passed"] and r.success["numerically_healthy"] and np.array_equal(r.rows, again.rows)),
                  "2_course": bool(np.radians(error) <= rules["course_limit_rad"]),
                  "3_step": bool(fine.success["all_passed"] == r.success["all_passed"] and step[t <= first].max() <= rules["step_limit_deg"])}}


def all_draws(path: Path, at: float) -> dict[str, Any] | None:
    """The 400 runs behind the uncertainty bands (scripts/n3_uncertainty.py), looked at for the start of the pinch."""
    if not path.exists():
        return None
    limit = yaml.safe_load(RULES.read_text(encoding="utf-8"))["course_limit_rad"]
    with np.load(path) as z:
        q, met, names = z["q"], z["passed"].astype(bool), [str(n) for n in z["names"]]
    targets, share = pinch(at)["policy"]["target_angles_rad"], target_share(0.02 * np.arange(q.shape[1]), at)
    off = np.stack([np.abs(q[:, :, names.index(j)] - share * v) for j, v in targets.items()], axis=-1).max(axis=(1, 2))
    peaks = np.degrees(q[:, :, [names.index(j) for j in INDEX]].max(axis=1))
    return {"runs": len(q), "met": int(met.sum()), "met_and_course_kept": int((met & (off <= limit)).sum()),
            "an_index_joint_beyond_88_deg": int((peaks > 88).any(axis=1).sum()),
            "median_largest_angle_of_index_mcp_pip_dip_deg": [round(float(v), 1) for v in np.median(peaks, axis=0)]}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--workers", type=int, default=3)
    args = ap.parse_args()
    rules = yaml.safe_load(RULES.read_text(encoding="utf-8"))
    n, times = int(rules["draws"]), [0.0, *rules["candidates_s"]]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(recorded, times))
        for row, at in zip(rows, times, strict=True):
            print(json.dumps(row), flush=True)
            runs = varied_runs(pool, at, n)
            row["varied"] = {
                "runs": n, "met": int(runs[:, 0].sum()), "course_kept": int((np.radians(runs[:, 1]) <= rules["course_limit_rad"]).sum()),
                "course_error_deg_median_95th_max": [round(float(v), 1) for v in np.percentile(runs[:, 1], [50, 95, 100])],
                "mean_force_N_min_median_max": [round(float(v), 2) for v in np.percentile(runs[:, 2], [0, 50, 100])]}
            row["rules"]["4_varied"] = row["varied"]["met"] >= rows[0]["varied"]["met"]
            print(at, row["varied"], row["rules"], flush=True)
    before, candidates = rows[0], rows[1:]
    chosen = next((r["target_reached_at_s"] for r in candidates if all(r["rules"].values())), None)
    # the runs of D4 were kept from before the change; without them (build/ is not in git) the stored numbers stay
    kept = json.loads(OUT.read_text(encoding="utf-8")).get("all_draws", {}) if OUT.exists() else {}
    every = {"pinch_of_d4": all_draws(RAW / "pinch_d4_400.npz", 0.0) or kept.get("pinch_of_d4"),
             "adopted": (all_draws(ROOT / "build" / "n3" / STUDY.stem / "pinch.npz", chosen) if chosen else None) or kept.get("adopted")}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps({"rules": RULES.relative_to(ROOT).as_posix(), "decision": rules["decision"],
                               "rules_sha256": hashlib.sha256(RULES.read_bytes().replace(b"\r\n", b"\n")).hexdigest(),
                               "pinch_of_d4": before, "candidates": candidates, "chosen_s": chosen,
                               "all_draws": every}, indent=1) + "\n",
                   encoding="utf-8", newline="\n")
    print("chosen:", chosen)


if __name__ == "__main__":
    main()
