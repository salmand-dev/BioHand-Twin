"""D4: checks reference model v2 against the rules in data/experiments/reference_model_v2.yaml.

Rules 1 and 2 (tasks pass, repeats are identical) are read from reports/P5/p5_tasks_summary.json. Rule 3 compares every
joint angle at 0.5 and 0.25 ms. Rule 4 starts the live server as a user would and measures how fast its simulated time
passes; run it on an otherwise idle computer. The pinch is the one of that day; its start was changed later (D5). ``--only live`` adds one more run to the recorded ones.

Usage: .venv/Scripts/python.exe scripts/d4_acceptance.py [--only step|live]    (about 3 minutes; live alone: 1)
Output: reports/D4/acceptance.json
"""

from __future__ import annotations

import argparse
import asyncio
import ctypes
import json
import socket
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from simulation.api import BioHandSession
from simulation.tasks import TASK_DIR, load_config_d4, run_task

OUT = ROOT / "reports" / "D4" / "acceptance.json"
RULES = ROOT / "data" / "experiments" / "reference_model_v2.yaml"
FINE_DT = 0.00025
LIMIT_DEG = 2.0                 # rule 3, tasks without contact
CONTACT_TASKS = ("pinch", "power_grip_proxy")
LIVE_SECONDS = 12.0
REAL_TIME = 0.95                # the live report of M6 called 0.99 to 1.02 real time; 5 % is left for the clock of one run
QUIET_PERCENT = 25.0            # chosen after the first runs: other programs had halved the speed. Busy runs are kept and shown
LIVE_MODES: dict[str, list[dict[str, Any]]] = {
    "muscle": [{"type": "set_mode", "mode": "muscle"}, {"type": "set_group", "group": "wrist_flexors", "value": 0.3}],
    "neural": [{"type": "set_mode", "mode": "neural"},
               {"type": "set_neural", "target_flexion_rad": 0.35, "feedback": True, "delay_steps": 20,
                "stretch_reflex": False, "motor_unit_pool": False}],
    "neural, everything on": [{"type": "set_mode", "mode": "neural"},
                              {"type": "set_neural", "target_flexion_rad": 0.35, "feedback": True, "delay_steps": 60,
                               "stretch_reflex": True, "motor_unit_pool": True}],
}


def step_change(task: str) -> dict[str, Any]:
    cfg = load_config_d4(task)
    a, b = run_task(cfg), run_task(cfg, timestep=FINE_DT)
    cols = [i for i, c in enumerate(a.columns) if c.startswith("q_") and c.endswith("_rad")]
    diff = np.degrees(np.abs(a.rows[:, cols] - b.rows[:, cols]))
    k, j = np.unravel_index(int(np.argmax(diff)), diff.shape)
    late = a.rows[:, 0] >= a.rows[-1, 0] - 0.5
    return {"task": task, "contact": task in CONTACT_TASKS, "largest_angle_change_deg": round(float(diff[k, j]), 3),
            "joint": a.columns[cols[j]][2:-4], "at_s": round(float(a.rows[k, 0]), 2),
            "largest_in_last_0p5s_deg": round(float(diff[late].max()), 3)}


def pinch_start() -> dict[str, Any]:
    """How the index finger moves before it reaches the thumb. No rule covers this; it was noticed in the step comparison."""
    r = run_task(load_config_d4("pinch"))
    names = ("mcp2_flexion_r", "pm2_flexion_r", "md2_flexion_r")
    q = np.degrees(np.stack([r.column(f"q_{n}_rad") for n in names], axis=1))
    target = np.degrees([load_config_d4("pinch")["policy"]["target_angles_rad"][n] for n in names])
    t, off = r.column("time_s"), np.abs(q - target).max(axis=1)
    k = int(np.argmax(q.min(axis=1)))
    return {"joints": list(names), "most_closed_at_s": round(float(t[k]), 2), "angles_then_deg": [round(float(v), 1) for v in q[k]],
            "target_deg": [round(float(v), 1) for v in target],
            "within_10_deg_of_target_from_s": round(float(t[np.nonzero(off > 10)[0][-1] + 1]), 2)}


def step_rule() -> dict[str, Any]:
    tasks = sorted(p.stem for p in TASK_DIR.glob("*.yaml"))
    with ProcessPoolExecutor(3) as pool:
        rows = {r.pop("task"): r for r in pool.map(step_change, tasks)}
    worst = max(r["largest_angle_change_deg"] for r in rows.values() if not r["contact"])
    return {"pinch_start": pinch_start(), "compared_ms": [0.5, 0.25], "limit_deg_without_contact": LIMIT_DEG, "largest_without_contact_deg": worst,
            "met": worst <= LIMIT_DEG, "tasks": rows}


async def _measure(port: int) -> dict[str, Any]:
    from websockets.asyncio.client import connect
    out: dict[str, Any] = {}
    for _ in range(120):                    # the server needs some seconds to build the model
        try:
            ws = await connect(f"ws://127.0.0.1:{port}", max_size=None)
            break
        except OSError:
            await asyncio.sleep(0.5)
    else:
        raise RuntimeError("the live server did not start")
    async with ws:
        for name, commands in LIVE_MODES.items():
            for c in [{"type": "reset"}, *commands]:
                await ws.send(json.dumps(c))
            settle = time.perf_counter() + 2.0
            first: tuple[float, float] | None = None
            frames = 0
            while True:
                msg = json.loads(await ws.recv())
                now = time.perf_counter()
                if msg["type"] == "error":
                    raise RuntimeError(msg["message"])
                if msg["type"] != "frame" or now < settle:
                    continue
                if first is None:
                    first = (now, msg["frame"]["time_s"])
                    continue
                frames += 1
                if now - first[0] >= LIVE_SECONDS:
                    wall = now - first[0]
                    out[name] = {"realtime_factor": round((msg["frame"]["time_s"] - first[1]) / wall, 3),
                                 "frames_per_s": round(frames / wall, 1), "seconds": round(wall, 1)}
                    break
    return out


def _processor_load(seconds: float = 3.0) -> float | None:
    """Processor use of the whole computer in percent (Windows only), taken while the server does not run."""
    if sys.platform != "win32":
        return None

    def times() -> tuple[int, int]:
        idle, kernel, user = ctypes.c_uint64(), ctypes.c_uint64(), ctypes.c_uint64()
        ctypes.windll.kernel32.GetSystemTimes(ctypes.byref(idle), ctypes.byref(kernel), ctypes.byref(user))
        return idle.value, kernel.value + user.value      # the kernel time includes the idle time

    a = times()
    time.sleep(seconds)
    b = times()
    return round(100.0 * (1.0 - (b[0] - a[0]) / (b[1] - a[1])), 1)


def live_rule(earlier: list[dict[str, Any]]) -> dict[str, Any]:
    before = _processor_load()
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    server = subprocess.Popen([sys.executable, str(ROOT / "scripts" / "biohand.py"), "live", "--port", str(port)],
                              cwd=ROOT, stdout=subprocess.DEVNULL)
    try:
        modes = asyncio.run(_measure(port))
    finally:
        server.terminate()
        server.wait(10)
    after = _processor_load()
    load = None if before is None or after is None else max(before, after)
    runs = [*earlier, {"load_of_other_programs_percent": load,       # the higher one of before and after the run
                       "met": all(m["realtime_factor"] >= REAL_TIME for m in modes.values()), "modes": modes}]
    quiet = [r["met"] for r in runs if (r["load_of_other_programs_percent"] or 0.0) <= QUIET_PERCENT]
    return {"limit": REAL_TIME, "quiet_percent": QUIET_PERCENT, "quiet_runs": len(quiet), "met": bool(quiet) and all(quiet),
            "runs": runs, "note": "development computer; the verdict counts every run with little load by other programs"}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", choices=["step", "live"])
    args = ap.parse_args()
    fingerprint = BioHandSession().fingerprint
    old = json.loads(OUT.read_text(encoding="utf-8")) if OUT.exists() else {}
    if old.get("model_fingerprint_sha256") != fingerprint:
        old = {}
    p5 = json.loads((ROOT / "reports" / "P5" / "p5_tasks_summary.json").read_text(encoding="utf-8"))
    result = {
        "rules": RULES.relative_to(ROOT).as_posix(),
        "decision": yaml.safe_load(RULES.read_text(encoding="utf-8"))["decision"],
        "model_fingerprint_sha256": fingerprint,
        "1_tasks": {"met": all(t["passed"] and t["healthy"] for t in p5.values()) and len(p5) == 8,
                    "passed": sorted(k for k, t in p5.items() if t["passed"] and t["healthy"])},
        "2_repeat": {"met": all(t["deterministic"] for t in p5.values())},
        "3_step": {**(old.get("3_step", {}) if args.only == "live" else step_rule()),
                   "same_verdict_at_0p25ms": all(t["passed"] == t["fine_dt_passed"] for t in p5.values())},
        "4_live": old.get("4_live", {}) if args.only == "step" else live_rule(
            old.get("4_live", {}).get("runs", []) if args.only == "live" else []),
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps({k: v for k, v in result.items() if k[0].isdigit()}, indent=1))


if __name__ == "__main__":
    main()
