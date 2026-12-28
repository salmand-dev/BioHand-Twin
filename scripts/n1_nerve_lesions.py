"""N1: joint-torque capacity after each nerve or branch lesion, at the neutral posture of the reference model.

Fixed before the first run:
* Targets: every nerve and branch that a Gray 1918 link names (data/anatomy/innervation.yaml).
* Both settings for muscles supplied by two nerves: shared "keep" and shared "remove" (bounds, not an answer).
* Measure: active isometric torque capacity per joint and direction (simulation/lesions.py), as a fraction of
  the intact capacity, at qpos0. A joint direction counts as "lost" below 10 % and as "weakened" below 50 %.

Writes reports/N1/lesion_capacity.json. It describes this model only: no atrophy, adaptation or sensory loss.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any

import mujoco

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from simulation.anatomy_catalog import Catalog
from simulation.lesions import (
    capacity_fraction,
    excitation_mask,
    lesion_set,
    lesion_targets,
    torque_capacity,
)
from simulation.patches import build_biohand_model

OUT = ROOT / "reports" / "N1" / "lesion_capacity.json"
LOST, WEAKENED = 0.10, 0.50


def summarise() -> dict[str, Any]:
    cat = Catalog.load()
    model = build_biohand_model().model
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    intact = torque_capacity(model, data)
    out: dict[str, Any] = {}
    for target, kind in lesion_targets(cat).items():
        for shared in ("keep", "remove"):
            L = lesion_set(cat, target, shared)
            frac = capacity_fraction(torque_capacity(model, data, excitation_mask(model, L.removed)), intact)
            lost = sorted(f"{j} {d}" for j, r in frac.items() for d, v in r.items() if v is not None and v < LOST)
            weak = sorted(f"{j} {d}" for j, r in frac.items() for d, v in r.items()
                          if v is not None and LOST <= v < WEAKENED)
            out[f"{target}|{shared}"] = {
                "target": target, "kind": kind, "shared": shared, "removed": list(L.removed),
                "shared_parts": list(L.shared_parts), "lost_below_10pct": lost, "weakened_below_50pct": weak,
                "capacity_fraction": {j: {d: (None if v is None else round(v, 4)) for d, v in r.items()}
                                      for j, r in frac.items()},
            }
    return {"description": __doc__.split("\n")[0], "fixed_before_running": __doc__.split("Fixed before the first run:")[1]
            .split("Writes")[0].strip(), "posture": "qpos0 (neutral)",
            "intact_capacity_Nm": {j: {k: round(v, 5) for k, v in r.items()} for j, r in intact.items()},
            "lesions": out}


def main() -> None:
    result = summarise()
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8")
    for key, r in result["lesions"].items():
        print(f"{key:38s} removed {len(r['removed']):2d}  lost {r['lost_below_10pct']}")


if __name__ == "__main__":
    main()
