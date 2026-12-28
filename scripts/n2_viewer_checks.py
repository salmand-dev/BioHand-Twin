"""Viewer checks of the illustrative muscles and nerves (N2): screenshots, shader vs GDScript reference, playback speed.

Needs a GPU, Godot (BIOHAND_GODOT, or godot on PATH), the locally built bone geometry,
recorded runs, and both files built by scripts/n2_fit_meshes.py and scripts/n2_fit_nerves.py.
Usage: .venv/Scripts/python.exe scripts/n2_viewer_checks.py [--only shots|shader|speed]
Writes reports/N2/screenshots/*.png and reports/N2/viewer_checks.json (numbers only). With --only, the other parts of
the JSON file keep their last values. Measure the speed on a cool, idle machine: this laptop slows down when hot.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))

from test_p7_viewer import GODOT, GODOT_APP

#: name, run, frame, view, layers, closer
SHOTS = (("forearm_palmar", "rest_neutral", 0, "palmar", "shapes,nerves,forearm", 1.2),
         ("forearm_dorsal", "rest_neutral", 0, "dorsal", "shapes,nerves,forearm", 1.1),
         ("hand_palmar", "rest_neutral", 0, "palmar", "shapes,nerves", 1.6),
         ("hand_dorsal", "rest_neutral", 0, "dorsal", "shapes,nerves", 1.2),
         ("grip_radial", "power_grip_proxy", 100, "radial", "shapes,nerves", 1.2),
         ("fist_palmar", "hand_closing", 75, "palmar", "shapes,nerves", 1.6),
         ("wrist_radial", "wrist_flexion_extension", 100, "radial", "shapes,nerves", 1.0),
         ("median_nerve_selected", "rest_neutral", 0, "palmar", "shapes,nerves,select:median", 1.6),
         ("activation_colours", "hand_closing", 75, "palmar", "shapes,forearm,activation", 1.2))
#: run, frame (while moving, so that a small error in time or place shows), view, layer
COMPARE = tuple((run, frame, view, layer) for run, frame, view in (("hand_closing", 14, "palmar"),
                                                                   ("wrist_deviation", 60, "dorsal"))
                for layer in ("muscles", "nerves"))
PERF_RUN = "hand_closing"
SHADER_LIMIT = 0.005                    # share of the layer's pixels
CONTROL_AT_LEAST = 0.1                  # the same share for a two-frame error: the comparison must be able to see it


def godot(script: str, *args: str) -> str:
    r = subprocess.run([str(GODOT), "--path", str(GODOT_APP), "--script", script, "--", *args],
                       capture_output=True, text=True, timeout=240, check=False)
    return r.stdout + r.stderr


def tagged(out: str, tag: str) -> dict[str, Any]:
    line = next((x for x in out.splitlines() if x.startswith(tag)), None)
    if line is None:
        raise RuntimeError(f"{tag} not printed:\n{out[-1500:]}")
    result: dict[str, Any] = json.loads(line[len(tag):])
    return result


def main() -> int:
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n")[0])
    ap.add_argument("--only", choices=("shots", "shader", "speed"))
    only = ap.parse_args().only
    out_dir = ROOT / "reports" / "N2" / "screenshots"
    out_dir.mkdir(parents=True, exist_ok=True)
    target = ROOT / "reports" / "N2" / "viewer_checks.json"
    report: dict[str, Any] = json.loads(target.read_text(encoding="utf-8")) if only else {}
    report["description"] = (__doc__ or "").split("\n")[0]
    if only in (None, "shots"):
        report["screenshots"] = []
        for name, run, frame, view, layers, closer in SHOTS:
            png = (out_dir / f"{name}.png").resolve()
            ok = "SCREENSHOT_SAVED" in godot("res://tools/screenshot_shapes.gd", run, str(frame), view, str(png),
                                             "with_bones", layers, str(closer))
            report["screenshots"].append({"file": png.relative_to(ROOT).as_posix(), "run": run, "frame": frame,
                                          "view": view, "layers": layers, "saved": ok})
    if only in (None, "shader"):
        report["shader_vs_reference"] = [tagged(godot("res://tools/check_shape_gpu.gd", run, str(frame), view, layer),
                                                "SHAPE_GPU_JSON ") for run, frame, view, layer in COMPARE]
    if only in (None, "speed"):
        report["playback"] = tagged(godot("res://tools/perf_layers.gd", PERF_RUN), "PERF_LAYERS_JSON ")
    target.write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=1))
    bad = [s["file"] for s in report.get("screenshots", []) if not s["saved"]]
    bad += [f"{c['layer']} {c['run']}" for c in report.get("shader_vs_reference", [])
            if c["share_differing"] > SHADER_LIMIT or c["control_share_differing"] < CONTROL_AT_LEAST]
    print("failed:", bad or "none")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
