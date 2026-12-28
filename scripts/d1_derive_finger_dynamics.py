"""Derive patch finger_dynamics_v1: published mass properties of the phalanges and measured finger joint damping.

Copies values from data/sources/hand_segment_dynamics.yaml to the bodies and joints named by the rules in
data/experiments/finger_dynamics_v1.yaml, next to the upstream values they replace. Checks the source against this
model and writes data/patches/finger_dynamics_v1.yaml and reports/D1/source_checks.json.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from simulation.myosim_source import build_myohand
from simulation.patches import INERTIA_ORDER, PATCH_DIR, REFERENCE_OSIM, inertia_matrix

SOURCE = "data/sources/hand_segment_dynamics.yaml"
JOINTS = {"mcp{}_flexion_r": "mcp", "pm{}_flexion_r": "pip", "md{}_flexion_r": "dip"}
PHALANGES = ("{}proxph_r", "midph{}_r", "distph{}_r")
DIGITS = (2, 3, 4, 5)


def mesh_centre(m: mujoco.MjModel, body: int) -> np.ndarray:
    """Centre of the bone's volume in the body frame (MuJoCo centres each mesh on it)."""
    geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] == body and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
    return np.mean([m.geom_pos[g] for g in geoms], axis=0)


def source_checks(m: mujoco.MjModel, segments: dict[str, Any]) -> dict[str, Any]:
    """Arithmetic and geometric checks of the transcribed table against this model."""
    hand = next(b for b in json.loads(REFERENCE_OSIM.read_text())["mobl_arms_bimanual"]["bodies"] if b["name"] == "hand_r")
    rows = {}
    for name, row in segments.items():
        if name == "carpal_bones":
            continue
        b = m.body(name).id
        principal, axes = np.linalg.eigh(inertia_matrix([row[k] for k in INERTIA_ORDER]))
        out = {"model_mass_g": round(float(m.body_mass[b]) * 1e3, 1), "source_mass_g": round(row["mass"] * 1e3, 1),
               "model_largest_inertia_over_source": round(float(m.body_inertia[b].max() / principal[-1]), 1),
               "source_centre_to_bone_centre_mm": round(float(np.linalg.norm(np.array(row["com"]) - mesh_centre(m, b))) * 1e3, 1),
               # bones are nearly round about their long axis: a wrong digit in a tensor element would show here
               "difference_of_the_two_larger_principal_inertias": round(float(1 - principal[1] / principal[2]), 4)}
        child = [m.body_pos[i] for i in range(m.nbody) if m.body_parentid[i] == b]
        if child:
            cos = abs(axes[:, 0] @ child[0]) / np.linalg.norm(child[0])
            out["long_axis_to_smallest_inertia_axis_deg"] = round(float(np.degrees(np.arccos(min(1.0, cos)))), 1)
        rows[name] = out
    return {"sum_of_source_masses_kg": round(sum(r["mass"] for r in segments.values()), 4),
            "hand_mass_of_the_parent_model_kg": hand["mass_kg"], "segments": rows}


def main() -> None:
    src = yaml.safe_load((ROOT / SOURCE).read_text(encoding="utf-8"))
    m = build_myohand("fragment").model
    changes: list[dict[str, Any]] = []
    for name in (p.format(d) for d in DIGITS for p in PHALANGES):
        b, row = m.body(name).id, src["segments"][name]
        changes.append({"field": "body_inertia", "body": name, "source_file": SOURCE, "source": "binder_markey2017",
                        "evidence": "published_model_parameter",
                        "upstream_mass_kg": round(float(m.body_mass[b]), 6),
                        "upstream_inertia_kgm2": [round(float(v), 10) for v in m.body_inertia[b]],
                        "mass_kg": row["mass"], "com_m": row["com"], "inertia_kgm2": [row[k] for k in INERTIA_ORDER]})
    for d in DIGITS:
        for joint, key in JOINTS.items():
            name = joint.format(d)
            changes.append({"field": "joint_damping", "joint": name, "source_file": SOURCE, "source": "kamper2002",
                            "source_joint": key,
                            "evidence": "measured" if d == 2 else "estimated_by_analogy_with_index",
                            "upstream_value_Nms_per_rad": round(float(m.dof_damping[m.joint(name).dofadr[0]]), 6),
                            "damping_Nms_per_rad": src["damping_Nms_per_rad"][key]})
    patch = {
        "patch_id": "finger_dynamics_v1", "version": 1, "status": "provisional",
        "classification": "published values replacing a numerical floor (inertia) and an unsourced constant (damping)",
        "approved_by": "project owner (2026-12-26)",
        "rationale": "Gap I1: phalanx inertias are a 1e-4 kg m2 floor; finger joint damping is 0.05 N m s/rad without a source.",
        "evidence": ["reports/D1/D1_REPORT.md", "reports/D1/source_checks.json", SOURCE],
        "limitations": "Masses and inertias are parameters of a published model, not measurements of one hand. The damping "
                       "article was read through two agreeing citations only. Digits 3-5 use the index finger's damping. "
                       "Armature, thumb, MCP abduction and wrist keep the upstream values.",
        "inertia_order": list(INERTIA_ORDER), "changes": changes}
    text = ("# GENERATED by scripts/d1_derive_finger_dynamics.py - do not edit numbers by hand.\n"
            + yaml.safe_dump(patch, sort_keys=False, allow_unicode=True, width=110))
    (PATCH_DIR / "finger_dynamics_v1.yaml").write_text(text, encoding="utf-8", newline="\n")
    checks = source_checks(m, src["segments"])
    out = ROOT / "reports" / "D1"
    out.mkdir(parents=True, exist_ok=True)
    (out / "source_checks.json").write_text(json.dumps(checks, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(checks["sum_of_source_masses_kg"], checks["hand_mass_of_the_parent_model_kg"])
    for name, row in checks["segments"].items():
        print(name, *row.values())


if __name__ == "__main__":
    main()
