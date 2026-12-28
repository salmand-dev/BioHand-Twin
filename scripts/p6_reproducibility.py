"""P6 reproducibility evidence: every task twice through the API; compare full-export hashes; validate frames.

Documented tolerance: bitwise identity for the same model fingerprint, MuJoCo version and platform
(tested here). Cross-timestep agreement is in reports/P5 (same success verdicts at half the step).
Cross-platform reproducibility is NOT tested.
Output: reports/P6/reproducibility.json
Usage: .venv/Scripts/python.exe scripts/p6_reproducibility.py [--task ID ...]    (the results of other tasks are kept)
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import jsonschema

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from simulation.api import load_schema, simulate_task
from simulation.tasks import TASK_DIR


def main() -> None:
    frame_schema, meta_schema = load_schema("telemetry_frame"), load_schema("session_metadata")
    names = sorted(p.stem for p in TASK_DIR.glob("*.yaml"))
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--task", nargs="*", choices=names, default=names)
    chosen, out = ap.parse_args().task, ROOT / "reports" / "P6"
    results = {} if set(chosen) == set(names) else json.loads((out / "reproducibility.json").read_text(encoding="utf-8"))["tasks"]
    for task in chosen:
        digests, n_frames, fingerprint = [], 0, ""
        for _ in range(2):
            session, frames = simulate_task(task, include_bodies=True)
            for f in frames:
                jsonschema.validate(f, frame_schema)
            jsonschema.validate(session.metadata(), meta_schema)
            digests.append(hashlib.sha256(json.dumps(frames, sort_keys=True).encode()).hexdigest())
            n_frames, fingerprint = len(frames), session.fingerprint
        results[task] = {"frames": n_frames, "schema_valid": True, "identical": digests[0] == digests[1],
                              "frames_sha256": digests[0], "model_fingerprint": fingerprint}
        print(task, results[task]["identical"], n_frames, digests[0][:16])
    out.mkdir(parents=True, exist_ok=True)
    (out / "reproducibility.json").write_text(json.dumps({
        "tolerance": "bitwise identity on the same platform, MuJoCo version and model fingerprint",
        "not_tested": "cross-platform (other OS/CPU) reproducibility",
        "tasks": dict(sorted(results.items()))}, indent=1) + "\n")


if __name__ == "__main__":
    main()
