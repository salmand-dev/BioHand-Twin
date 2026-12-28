"""Run all P5 functional tasks; write telemetry, summaries, determinism and timestep-sensitivity evidence.

Outputs reports/P5/tasks/<id>/timeseries.csv and summary.json, plus reports/P5/p5_tasks_summary.json.
Usage: .venv/Scripts/python.exe scripts/p5_run_tasks.py [--task ID ...]    (the results of other tasks are kept)
"""

from __future__ import annotations

import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from simulation.tasks import TASK_DIR, load_config, run_task

FINE_DT = 0.00025     # half of the reference model's step


def runs(task: str) -> tuple[dict[str, Any], Any, Any, Any]:
    cfg = load_config(task)
    return cfg, run_task(cfg), run_task(cfg), run_task(cfg, timestep=FINE_DT)


def main() -> None:
    names = sorted(p.stem for p in TASK_DIR.glob("*.yaml"))
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--task", nargs="*", choices=names, default=names)
    chosen = ap.parse_args().task
    out_dir, path = ROOT / "reports" / "P5" / "tasks", ROOT / "reports" / "P5" / "p5_tasks_summary.json"
    with ProcessPoolExecutor(3) as pool:
        results = list(pool.map(runs, chosen))
    summary = {} if set(chosen) == set(names) else json.loads(path.read_text(encoding="utf-8"))
    for cfg, res, again, fine in results:
        task_dir = out_dir / cfg["id"]
        task_dir.mkdir(parents=True, exist_ok=True)
        (task_dir / "timeseries.csv").write_text(res.to_csv(), encoding="utf-8")
        keys = [k for k, v in res.metrics.items() if isinstance(v, (int, float)) and not isinstance(v, bool)]
        sens = {k: {"dt_0p0005": res.metrics[k], "dt_0p00025": fine.metrics[k],
                    "abs_diff": round(abs(float(res.metrics[k]) - float(fine.metrics[k])), 6)} for k in keys}
        record = {"id": cfg["id"], "description": cfg["description"], "config": f"data/experiments/tasks/{cfg['id']}.yaml",
                  "meta": res.meta, "metrics": res.metrics, "success": res.success,
                  "deterministic_repeat": bool(np.array_equal(res.rows, again.rows)),
                  "timestep_sensitivity": sens,
                  "fine_dt_success": fine.success["all_passed"]}
        (task_dir / "summary.json").write_text(json.dumps(record, indent=1) + "\n")
        summary[cfg["id"]] = {"passed": res.success["all_passed"], "healthy": res.success["numerically_healthy"],
                              "deterministic": record["deterministic_repeat"],
                              "fine_dt_passed": record["fine_dt_success"],
                              "checks": [(c["metric"], c["op"], c["value"], c["observed"], c["passed"])
                                         for c in res.success["checks"]],
                              "max_limit_violation_deg": round(float(np.degrees(res.metrics["max_limit_violation_rad"])), 2),
                              "outside_envelope_fraction": res.metrics["fraction_samples_outside_muscle_validity_envelope"],
                              "max_KE_J": res.metrics["max_kinetic_energy_J"]}
        print(cfg["id"], json.dumps(summary[cfg["id"]]))
    path.write_text(json.dumps(dict(sorted(summary.items())), indent=1) + "\n")


if __name__ == "__main__":
    main()
