"""D6: the pinch with a closing time of 0.75 s against 0.5 s, on the same 400 varied runs. Rules: data/experiments/pinch_start_v2.yaml.

Usage: .venv/Scripts/python.exe scripts/d6_pinch_time.py [--workers 3]    (about 20 minutes per closing time; finished runs are reused)
Output: reports/D6/pinch_time.json. Raw runs stay in build/d6 (not in git), in the format of scripts/n3_uncertainty.py.
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from math import comb
from pathlib import Path
from typing import Any

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from simulation.api import model_fingerprint_exact as model_fingerprint
from simulation.tasks import config_sha256, load_config, prepare_task, run_task, target_share
from simulation.uncertainty import (
    STUDY,
    apply_factors,
    convergence,
    draws,
    factors,
    load_study,
    parameters,
    run_sample,
)

RULES = ROOT / "data" / "experiments" / "pinch_start_v2.yaml"
OUT, RAW = ROOT / "reports" / "D6" / "pinch_time.json", ROOT / "build" / "d6"
INDEX = ("mcp2_flexion_r", "pm2_flexion_r", "md2_flexion_r")
FRAME_S, CHUNK = 0.02, 10
_worker: dict[float, tuple[dict[str, Any], Any]] = {}


def pinch(reached_at_s: float) -> dict[str, Any]:
    """The task as it is now, with the given closing time."""
    cfg = copy.deepcopy(load_config("pinch"))
    cfg["policy"]["target_reached_at_s"] = reached_at_s
    return cfg


def varied(job: tuple[float, list[int]]) -> list[tuple[np.ndarray, bool, bool, float, list[str]]]:
    at, runs = job
    if at not in _worker:
        cfg = pinch(at)
        _worker[at] = cfg, prepare_task(cfg)
    (cfg, prep), study = _worker[at], load_study(STUDY)
    params, out = parameters(study), []
    for i in runs:
        _, names, s = run_sample(cfg, prep, params, factors(params, draws(study, params, i)), study)
        q = np.full((round(cfg["duration_s"] / FRAME_S) + 1, len(names)), np.nan, dtype=np.float32)
        q[: len(s.q)] = s.q[: len(q)]
        out.append((q, s.ok and len(s.q) == len(q), s.passed, s.outside_envelope, names))
    return out


def collect(pool: ProcessPoolExecutor, at: float, n: int) -> dict[str, np.ndarray]:
    cfg, study, path = pinch(at), load_study(STUDY), RAW / f"pinch_{at:g}.npz"
    # the key of n3_uncertainty.py, so an adopted time does not have to be run again there
    key = f"{study['sha256']} {model_fingerprint(prepare_task(cfg).model)} {config_sha256(cfg)}"
    if path.exists():
        with np.load(path) as z:
            if str(z["key"]) == key and len(z["runs"]) == n:
                return {k: z[k] for k in z.files}
    rows = []
    for part in pool.map(varied, [(at, list(range(i, min(n, i + CHUNK)))) for i in range(0, n, CHUNK)]):
        rows += part
        print(f"{at:g} s: {len(rows)} runs done", flush=True)
    out = {"runs": np.arange(n), "q": np.stack([r[0] for r in rows]), "ok": np.array([r[1] for r in rows]),
           "passed": np.array([r[2] for r in rows]), "outside": np.array([r[3] for r in rows]),
           "names": np.array(rows[0][4]), "key": np.array(key)}
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, **out)  # type: ignore[arg-type]
    return out


def sign_test(better: int, worse: int) -> float:
    """Chance of at least ``better`` of the differing pairs going one way if both ways were equally likely (exact, one-sided)."""
    n = better + worse
    return sum(comb(n, k) for k in range(better, n + 1)) / 2**n


def looked_at(raw: dict[str, np.ndarray], at: float, limit: float) -> dict[str, np.ndarray]:
    """Per run: passed, stayed near the moving target, an index joint beyond 88 deg, largest distance from the target (deg)."""
    q, names = raw["q"], [str(n) for n in raw["names"]]
    share = target_share(FRAME_S * np.arange(q.shape[1]), at)
    off = np.stack([np.abs(q[:, :, names.index(j)] - share * v) for j, v in pinch(at)["policy"]["target_angles_rad"].items()],
                   axis=-1).max(axis=(1, 2))
    return {"ok": raw["ok"].astype(bool), "passed": raw["passed"].astype(bool), "course": off <= limit, "off": np.degrees(off),
            "limit": np.degrees(q[:, :, [names.index(j) for j in INDEX]].max(axis=(1, 2))) > 88}


def withheld_bands(raw: dict[str, np.ndarray]) -> list[str]:
    """Joints whose band does not meet the convergence rule of the uncertainty study. Reported, not judged."""
    study = load_study(STUDY)
    chk, pct = study["checks"], [float(p) for p in study["percentiles"]]
    ok = convergence(raw["q"].astype(float), pct, chk["convergence_limit_deg"], chk["convergence_limit_share_of_width"])["ok"]
    return [str(n) for n, good in zip(raw["names"], ok, strict=True) if not good]


def missed(job: tuple[float, int]) -> dict[str, Any]:
    """One missed run again, for the force and posture of its last 0.5 s. Reported, not judged."""
    at, i = job
    cfg, study = pinch(at), load_study(STUDY)
    params = parameters(study)
    f = factors(params, draws(study, params, i))
    m = run_task(cfg, model_hook=lambda model: apply_factors(model, params, f)).metrics
    return {"draw": i, "index_mcp_stiffness_factor": round(f["stiffness_mcp2_flexion_r"], 2),
            "mean_force_N": round(m["pinch_force_mean_last_0p5s"], 2), "lowest_force_N": round(m["pinch_force_min_last_0p5s"], 2),
            "posture_error_deg": round(float(np.degrees(m["posture_error_last_0p5s"])), 1)}


def judge(now: dict[str, np.ndarray], new: dict[str, np.ndarray], rules: dict[str, Any]) -> dict[str, Any]:
    first, last = rules["draws"]["unseen"]
    a, b = now["passed"][first:last + 1], new["passed"][first:last + 1]
    better, worse = int((b & ~a).sum()), int((a & ~b).sum())
    p = sign_test(better, worse)
    course = [int((d["passed"] & d["course"]).sum()) for d in (now, new)]
    met = {"1_unseen": bool(b.sum() > a.sum() and p <= rules["sign_test_limit"]),
           "2_all": bool(new["passed"].sum() > now["passed"].sum()), "3_course": course[1] >= course[0], "4_healthy": bool(new["ok"].all())}
    return {"unseen_draws": {"runs": len(a), "passed_now": int(a.sum()), "passed_candidate": int(b.sum()),
                             "only_candidate_passes": better, "only_now_passes": worse, "sign_test_p": round(p, 5)},
            "rules": met, "adopted": all(met.values())}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--workers", type=int, default=3)
    args = ap.parse_args()
    rules = yaml.safe_load(RULES.read_text(encoding="utf-8"))
    times, n, seen = (rules["current_s"], rules["candidate_s"]), int(rules["draws"]["runs"]), rules["draws"]["seen_before"][1] + 1
    with ProcessPoolExecutor(args.workers) as pool:
        raw = [collect(pool, at, n) for at in times]
        data = [looked_at(r, at, rules["course_limit_rad"]) for r, at in zip(raw, times, strict=True)]
        details = list(pool.map(missed, [(times[1], int(i)) for i in np.flatnonzero(~data[1]["passed"])]))
    rows = [{"target_reached_at_s": at, "runs": n, "passed": int(d["passed"].sum()), "passed_of_first_100": int(d["passed"][:seen].sum()),
             "passed_and_course_kept": int((d["passed"] & d["course"]).sum()),
             "passed_and_course_kept_unseen": int((d["passed"] & d["course"])[seen:].sum()), "an_index_joint_beyond_88_deg": int(d["limit"].sum()),
             "unhealthy": int((~d["ok"]).sum()), "missed_draws": [int(i) for i in np.flatnonzero(~d["passed"])],
             "course_error_deg_median_95th_max": [round(float(v), 1) for v in np.percentile(d["off"], [50, 95, 100])],
             "joints_without_a_band": withheld_bands(r)}
            for at, d, r in zip(times, data, raw, strict=True)]
    result = {"rules": RULES.relative_to(ROOT).as_posix(), "decision": rules["decision"],
              "rules_sha256": hashlib.sha256(RULES.read_bytes().replace(b"\r\n", b"\n")).hexdigest(), "times": rows, **judge(*data, rules),
              "missed_at_candidate": details}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(result, indent=1))


if __name__ == "__main__":
    main()
