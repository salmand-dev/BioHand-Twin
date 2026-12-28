"""N3: run every task many times with published parameter spreads and write the percentile bands.

The rules are in data/experiments/uncertainty_v2.yaml and were fixed before the first run. ``--v1`` repeats the first version
(uncertainty_v1.yaml, reference model v1), which D1 to D3 refer to; it writes to reports/N3/v1 and no viewer bands.

Outputs:
  reports/N3/uncertainty_summary.json       spreads, convergence, widths, main drivers, failed runs
  godot_app/data/uncertainty/<task>.json    the band the viewer draws (percentiles only)
  build/n3/<study>/<task>.npz               every run (not in git)

Usage: .venv/Scripts/python.exe scripts/n3_uncertainty.py [--task ID ...] [--workers 3] [--v1]
Finished tasks are kept in build/n3 and are not run again unless the study or the model changes.
"""

from __future__ import annotations

import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from simulation.api import model_fingerprint, model_fingerprint_exact, model_fingerprint_v1
from simulation.tasks import TASK_DIR, config_sha256, prepare_task, run_task
from simulation.uncertainty import (
    BODY_SIZE,
    STUDY,
    STUDY_V1,
    apply_factors,
    check_targets,
    convergence,
    criteria_met,
    draw_names,
    draws,
    factors,
    load_study,
    loadings,
    own_draw,
    parameters,
    run_sample,
    study_task,
)

RAW, BANDS, REPORT = ROOT / "build" / "n3", ROOT / "godot_app" / "data" / "uncertainty", ROOT / "reports" / "N3"
CHUNK = 20
SCOPE = ("Covers only the listed published spreads. Not a confidence interval of a real hand: geometry, muscle curves, "
         "the task's input and every parameter without a published spread are fixed.")
_worker: dict[str, Any] = {}


def _load(path: Path, task: str) -> None:
    """Task, model and rules of this worker process, built once per task."""
    if _worker.get("key") != (path, task):
        study = load_study(path)
        cfg, params = study_task(study, task), parameters(study)
        prepared = prepare_task(cfg)
        check_targets(prepared.model, params)
        _worker.update(key=(path, task), cfg=cfg, prepared=prepared, study=study, params=params)


def _run_chunk(path: Path, task: str, shape: str, runs: list[int]) -> dict[str, np.ndarray]:
    _load(path, task)
    cfg, prep, params, study = (_worker[k] for k in ("cfg", "prepared", "params", "study"))
    floor = float(study["distribution"]["shape_check"]["floor_factor"])
    out = []
    for i in runs:
        f = factors(params, draws(study, params, i), shape, floor)
        _, names, s = run_sample(cfg, prep, params, f, study)
        q = np.full((round(cfg["duration_s"] / 0.02) + 1, len(names)), np.nan, dtype=np.float32)
        q[: len(s.q)] = s.q[: len(q)]           # a run that stopped early keeps NaN and is counted as failed
        out.append((q, s.ok and len(s.q) == len(q), s.passed, s.outside_envelope))
    return {"runs": np.array(runs), "q": np.stack([o[0] for o in out]), "ok": np.array([o[1] for o in out]),
            "passed": np.array([o[2] for o in out]), "outside": np.array([o[3] for o in out]), "names": np.array(names)}


def collect(pool: ProcessPoolExecutor, source: Path, task: str, shape: str, study: dict[str, Any], fingerprint: str) -> dict[str, np.ndarray]:
    path = RAW / study["study_id"] / (f"{task}.npz" if shape == "log-normal" else f"{task}_{shape}.npz")
    # version 1 did not store the task's settings
    key = f"{study['sha256']} {fingerprint}" + ("" if source == STUDY_V1 else f" {config_sha256(study_task(study, task))}")
    if path.exists():
        with np.load(path) as z:
            if str(z["key"]) == key:
                return {k: z[k] for k in z.files}
    n = int(study["runs"])
    parts = list(pool.map(_run_chunk, *zip(*[(source, task, shape, list(range(i, min(n, i + CHUNK))))
                                             for i in range(0, n, CHUNK)], strict=True)))
    out = {k: np.concatenate([p[k] for p in parts]) for k in ("runs", "q", "ok", "passed", "outside")}
    out["names"], out["key"] = parts[0]["names"], np.array(key)
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, **out)  # type: ignore[arg-type]
    return out


def _pinch_force(source: Path, z: dict[str, float], scale: dict[str, float] | None = None) -> tuple[float, float, bool, float]:
    """Mean and lowest pinch force and largest posture error (deg) in the last 0.5 s, and whether the task's criteria are met.

    ``scale`` sets the factors of some parameters directly instead of drawing them."""
    _load(source, "pinch")
    f = {**factors(_worker["params"], z), **(scale or {})}
    res = run_task(_worker["cfg"], prepared=_worker["prepared"],
                   model_hook=lambda m: apply_factors(m, _worker["params"], f))
    return (res.metrics["pinch_force_mean_last_0p5s"], res.metrics["pinch_force_min_last_0p5s"],
            criteria_met(_worker["study"], res.success), float(np.degrees(res.metrics["posture_error_last_0p5s"])))


def index_mcp_spring(pool: ProcessPoolExecutor, source: Path, study: dict[str, Any], raw: dict[str, np.ndarray]) -> dict[str, Any]:
    """The missed runs counted by the stiffness of the index MCP joint, and pinches in which only its spring and damping change."""
    params, spring = parameters(study), "stiffness_mcp2_flexion_r"
    k = np.array([factors(params, draws(study, params, int(i)))[spring] for i in raw["runs"]])
    fifths = np.array_split(np.argsort(k), 5)
    one, sizes = {p.id: 1.0 for p in params}, [0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.25, 1.5]
    alone = list(pool.map(_pinch_force, [source] * len(sizes), [dict.fromkeys(draw_names(params), 0.0)] * len(sizes),
                          [{**one, spring: s, "damping_mcp2_flexion_r": s} for s in sizes]))
    return {"missed_by_index_mcp_stiffness": [{"factor_from": round(float(k[f].min()), 2), "factor_to": round(float(k[f].max()), 2),
                                               "runs": len(f), "missed": int((~raw["passed"][f]).sum())} for f in fifths],
            "index_mcp_spring_and_damping_only": [
                {"factor": s, "mean_force_N": round(a, 2), "lowest_force_N": round(b, 2), "met": c, "posture_error_deg": round(e, 1)}
                for s, (a, b, c, e) in zip(sizes, alone, strict=True)]}


def pinch_follow_up(pool: ProcessPoolExecutor, source: Path, study: dict[str, Any], raw: dict[str, np.ndarray]) -> dict[str, Any]:
    """Pinch force against body size, and the runs that missed the criteria. Not part of the rules fixed in advance."""
    params = parameters(study)
    still, force = dict.fromkeys(draw_names(params), 0.0), partial(_pinch_force, source)
    sizes = [-2.0, -1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5, 2.0]
    sweep = list(pool.map(force, [{**still, BODY_SIZE: s} for s in sizes]))
    missed = [int(i) for i in raw["runs"][~raw["passed"]]]
    again = np.array([row[:2] for row in pool.map(force, [draws(study, params, i) for i in missed], chunksize=8)]).reshape(-1, 2)
    v1 = source == STUDY_V1
    return {"note": "Run after the main results were seen, to explain them.",
            **({} if v1 else index_mcp_spring(pool, source, study, raw)),
            "body_size_only": [{"body_size_sd": s, "mean_force_N": round(a, 2), "lowest_force_N": round(b, 2), "met": c,
                                **({} if v1 else {"posture_error_deg": round(e, 1)})}
                               for s, (a, b, c, e) in zip(sizes, sweep, strict=True)],
            "runs_that_missed": {"count": len(missed), "with_contact_lost": int((again[:, 1] <= 0).sum()),
                                 "mean_force_N_min_median_max": [round(float(v), 2) for v in np.percentile(again[:, 0], [0, 50, 100])]
                                 if missed else []}}


def rank(x: np.ndarray) -> np.ndarray:
    return np.argsort(np.argsort(x, axis=0), axis=0).astype(float)


def drivers(study: dict[str, Any], runs: np.ndarray, values: np.ndarray, top: int = 3) -> list[dict[str, Any]]:
    """Rank correlation of each parameter's draw with a joint angle: which published spreads go with it most."""
    params = parameters(study)
    # finger parameters share the draws of the measured people, so their rows are correlated with each other
    each = [draws(study, params, int(i)) for i in runs]
    z = np.array([[d[BODY_SIZE], *[own_draw(p, d) for p in params]] for d in each])
    names = [BODY_SIZE, *[p.id for p in params]]
    r = np.corrcoef(rank(z).T, rank(values))[-1, :-1]
    order = np.argsort(-np.abs(r))[:top]
    # below 0.2 a correlation from 400 runs is weak; it is not listed as a driver
    return [{"draw": names[i], "rank_correlation": round(float(r[i]), 2)} for i in order if abs(r[i]) >= 0.2]


def summarise(task: str, study: dict[str, Any], raw: dict[str, np.ndarray], alt: dict[str, np.ndarray] | None,
              fingerprint: str, nominal: np.ndarray) -> dict[str, Any]:
    chk, pct = study["checks"], [float(p) for p in study["percentiles"]]
    ok = raw["ok"]
    q = raw["q"][ok].astype(float)
    failed = 1.0 - float(ok.mean())
    conv = convergence(q, pct, chk["convergence_limit_deg"], chk["convergence_limit_share_of_width"])
    bands = np.percentile(q, pct, axis=0)
    names = [str(n) for n in raw["names"]]
    shown = failed <= chk["failed_share_limit"]
    rows, band_joints = {}, {}
    for j, name in enumerate(names):
        width = np.degrees(bands[-1, :, j] - bands[0, :, j])
        t = int(np.argmax(width))
        inside = (nominal[:, j] >= bands[0, :, j] - 1e-6) & (nominal[:, j] <= bands[-1, :, j] + 1e-6)
        row = {"largest_width_deg": round(float(width[t]), 2), "at_time_s": round(0.02 * t, 2),
               "final_width_deg": round(float(width[-1]), 2),
               "recorded_curve_inside_band_share": round(float(inside.mean()), 3),
               "half_vs_all_change_deg": round(float(conv["change_deg"][j]), 3), "converged": bool(conv["ok"][j])}
        if width[t] >= 0.5:
            row["drivers_at_largest_width"] = drivers(study, raw["runs"][ok], q[:, t, j])
        if alt is not None:
            other = np.percentile(alt["q"][alt["ok"]].astype(float), pct, axis=0)[[0, -1], :, j]
            row["other_shape_change_deg"] = round(float(np.degrees(np.abs(other - bands[[0, -1], :, j])).max()), 2)
        rows[name] = row
        if shown and row["converged"]:
            band_joints[name] = {f"p{p:g}": [round(float(v), 5) for v in bands[k, :, j]] for k, p in enumerate(pct)}
    growth = {str(n): round(float(np.degrees(np.abs(np.percentile(q[:n], [pct[0], pct[-1]], axis=0)
                                                    - bands[[0, -1]])).max()), 2)
              for n in (50, 100, 200, 300) if n < len(q)}
    if study["study_id"] != "uncertainty_v1":            # the viewer shows the current reference model
        BANDS.mkdir(parents=True, exist_ok=True)
        (BANDS / f"{task}.json").write_text(json.dumps({
            "study": study["study_id"], "task": task, "task_sha256": config_sha256(study_task(study, task)),
            "fingerprint_sha256": fingerprint, "runs": len(q),
            "percentiles": pct, "varied_parameters": len(parameters(study)), "scope": SCOPE,
            "time_s": [round(0.02 * k, 2) for k in range(q.shape[1])], "joints": band_joints},
            separators=(",", ":")) + "\n", encoding="utf-8", newline="\n")
    # runs 0 and 1 at the final time, so that a test on any platform can repeat them
    spot = {str(i): [round(float(v), 3) for v in np.degrees(raw["q"][i, -1])] for i in (0, 1)}
    return {"runs": len(ok), "failed_runs": int((~ok).sum()), "band_shown": shown, "fingerprint_sha256": fingerprint,
            "success_criteria_met_share": round(float(raw["passed"][ok].mean()), 4),
            "worst_edge_change_against_all_runs_deg": growth,
            "joints_without_converged_band": [n for n in names if not rows[n]["converged"]],
            "final_angles_deg_of_runs": spot, "joints": rows}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--task", nargs="*", default=sorted(p.stem for p in TASK_DIR.glob("*.yaml")))
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--v1", action="store_true", help="the first version, on reference model v1")
    args = ap.parse_args()
    source = STUDY_V1 if args.v1 else STUDY
    identity = model_fingerprint_v1 if args.v1 else model_fingerprint
    exact = model_fingerprint_v1 if args.v1 else model_fingerprint_exact   # for the raw runs stored on this computer
    study = load_study(source)
    params = parameters(study)
    path = (REPORT / "v1" if args.v1 else REPORT) / "uncertainty_summary.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    old = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    tasks = old.get("tasks", {}) if old.get("study_sha256") == study["sha256"] else {}
    one = {p.id: 1.0 for p in params}
    with ProcessPoolExecutor(args.workers) as pool:
        for task in args.task:
            cfg = study_task(study, task)
            prep = prepare_task(cfg)
            check_targets(prep.model, params)
            fp, raw_key = identity(prep.model), exact(prep.model)
            apply_factors(prep.model, params, one)
            if exact(prep.model) != raw_key:
                raise RuntimeError("factors of one changed the model")
            _, _, nominal = run_sample(cfg, prep, params, one, study)
            raw = collect(pool, source, task, "log-normal", study, raw_key)
            check = study["distribution"]["shape_check"]
            alt = collect(pool, source, task, check["alternative"], study, raw_key) if task in check["tasks"] else None
            tasks[task] = summarise(task, study, raw, alt, fp, nominal.q)
            if task == "pinch":
                tasks[task]["follow_up"] = pinch_follow_up(pool, source, study, raw)
            widest = max(tasks[task]["joints"].items(), key=lambda kv: kv[1]["largest_width_deg"])
            print(task, "failed", tasks[task]["failed_runs"], "| criteria met", tasks[task]["success_criteria_met_share"],
                  "| widest", widest[0], widest[1]["largest_width_deg"], "deg | not converged",
                  tasks[task]["joints_without_converged_band"], flush=True)
    summary = {
        "study": study["study_id"], "study_sha256": study["sha256"], "seed": study["seed"], "runs": study["runs"],
        "percentiles": study["percentiles"], "scope": SCOPE,
        "parameters": {p.id: {"kind": p.kind, "targets": list(p.targets), "relative_sd": round(p.cv, 3),
                              "shared_through_body_size": round(loadings(p)[0], 3), "own": round(loadings(p)[1], 3),
                              "published": p.published, "source_file": p.source_file} for p in params},
        "fixed": study["fixed"], "tasks": dict(sorted(tasks.items()))}
    path.write_text(json.dumps(summary, indent=1, ensure_ascii=False) + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
