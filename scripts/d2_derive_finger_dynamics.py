"""Derive patch finger_dynamics_v2: measured stiffness and damping of every finger joint, with the inertias of v1.

Rules: data/experiments/finger_dynamics_v2.yaml. Joint spring = measured mean - the stiffness that the model's relaxed
muscles give in every posture of the finger, never below zero. Writes data/patches/finger_dynamics_v2.yaml and
reports/D2/source_checks.json: checks of the transcribed tables, and the free oscillation of each joint calculated from
the model next to the one measured.
"""

from __future__ import annotations

import json
import sys
from itertools import product
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from fix_derive_passive_stiffness import passive_torque

from simulation.contact import contact_force as fitted_force
from simulation.contact import impedance, pulp_force, two_pulps
from simulation.myosim_source import build_myohand
from simulation.patches import PATCH_DIR, REFERENCE_V1, build_biohand_model

SOURCE = "data/sources/finger_passive_dynamics.yaml"
ARMATURE, TIMESTEP, LIMIT_IMPEDANCE = 1e-6, 0.001, 0.9975


def muscle_stiffness_range(m: mujoco.MjModel, joint: str) -> tuple[float, float]:
    """Smallest and largest stiffness (N m/rad) the relaxed muscles give one finger joint over the finger's postures.

    Postures: MCP, PIP and DIP flexion of the same finger at 0, 30 and 60 deg; the joint itself moves by +-5 deg.
    """
    digit = joint.split("_")[0][-1]
    chain = [m.joint(n.format(digit)).qposadr[0] for n in ("mcp{}_flexion_r", "pm{}_flexion_r", "md{}_flexion_r")]
    own, dof = m.joint(joint).qposadr[0], int(m.joint(joint).dofadr[0])
    d, step, found = mujoco.MjData(m), np.radians(5.0), []
    for posture in product((0.0, 30.0, 60.0), repeat=3):
        torque = []
        for sign in (1.0, -1.0):
            d.qpos[:] = m.qpos0
            d.qpos[chain] = np.radians(posture)
            d.qpos[own] += sign * step
            torque.append(passive_torque(m, d, dof))
        found.append(float((torque[1] - torque[0]) / (2 * step)))
    return min(found), max(found)


def joint_inertia(m: mujoco.MjModel, joint: str) -> float:
    """Inertia about one joint at neutral with the other joints held, without armature (kg m2)."""
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    k = int(m.joint(joint).dofadr[0])
    unit, out = np.zeros(m.nv), np.zeros(m.nv)
    unit[k] = 1.0
    mujoco.mj_mulM(m, d, out, unit)
    return float(out[k] - m.dof_armature[k])


def oscillation(k: float, b: float, i: float) -> tuple[float, float]:
    """Natural frequency (Hz) and damping ratio of I q'' + B q' + K q = 0."""
    return float(np.sqrt(k / i) / (2 * np.pi)), float(b / (2 * np.sqrt(k * i)))


def main() -> None:
    src = yaml.safe_load((ROOT / SOURCE).read_text(encoding="utf-8"))
    v1 = yaml.safe_load((PATCH_DIR / "finger_dynamics_v1.yaml").read_text(encoding="utf-8"))
    upstream = build_myohand("fragment").model
    base = build_biohand_model(tuple(p for p in REFERENCE_V1 if p != "passive_stiffness_v1")).model
    changes: list[dict[str, Any]] = [ch for ch in v1["changes"] if ch["field"] == "body_inertia"]
    joints: dict[str, Any] = {}
    for joint, row in src["joints"].items():
        k = np.array([np.nan if v is None else v for v in row["values_Nm_per_rad"]], dtype=float)
        b = np.array([np.nan if v is None else v for v in row["damping_Nms_per_rad"]], dtype=float)
        i = np.array(row["source_inertia_kgm2"], dtype=float)
        target, damping, muscle = float(np.nanmean(k)), float(np.nanmean(b)), muscle_stiffness_range(base, joint)
        dof = int(upstream.joint(joint).dofadr[0])
        label = {"joint": joint, "source_file": SOURCE, "source": "tsakonas2023", "evidence": "measured"}
        changes.append({"field": "joint_stiffness", **label, "target_total_Nm_per_rad": round(target, 8),
                        "model_muscle_k_Nm_per_rad": round(max(0.0, muscle[0]), 6),
                        "stiffness_Nm_per_rad": round(min(target, max(0.0, target - max(0.0, muscle[0]))), 6)})
        changes.append({"field": "joint_damping", **label,
                        "upstream_value_Nms_per_rad": round(float(upstream.dof_damping[dof]), 6),
                        "damping_Nms_per_rad": round(damping, 10)})
        changes.append({"field": "joint_armature", "joint": joint, "evidence": "numerical_setting",
                        "upstream_value_kgm2": round(float(upstream.dof_armature[dof]), 8), "armature_kgm2": ARMATURE})
        solimp = [float(v) for v in upstream.jnt_solimp[upstream.joint(joint).id]]
        changes.append({"field": "joint_limit_softness", "joint": joint, "evidence": "numerical_setting", "upstream_solimp": solimp,
                        "solref": [2 * TIMESTEP, 1.0], "solimp": [LIMIT_IMPEDANCE, LIMIT_IMPEDANCE, *solimp[2:]]})
        hz, ratio = np.sqrt(k / i) / (2 * np.pi), b / (2 * np.sqrt(k * i))
        joints[joint] = {"people": int(np.isfinite(k).sum()), "stiffness_mean_sd": [round(target, 5), round(float(np.nanstd(k, ddof=1)), 5)],
                         "damping_mean_sd": [float(f"{damping:.3g}"), float(f"{np.nanstd(b, ddof=1):.3g}")],
                         "model_relaxed_muscles_k_min_max": [round(v, 5) for v in muscle],
                         "measured_hz_mean_min_max": [round(float(f(hz)), 1) for f in (np.nanmean, np.nanmin, np.nanmax)],
                         "measured_ratio_mean_min_max": [round(float(f(ratio)), 2) for f in (np.nanmean, np.nanmin, np.nanmax)]}
    changes.append({"field": "timestep", "evidence": "numerical_setting", "upstream_value_s": float(upstream.opt.timestep),
                    "patched_value_s": TIMESTEP})
    patch = {
        "patch_id": "finger_dynamics_v2", "version": 1, "status": "provisional",
        "classification": "published values replacing a numerical floor (inertia), an unsourced constant (damping) and "
                          "missing or assumed stiffness; three numerical settings",
        "approved_by": "project owner (2026-12-26, after D3); part of the reference model since then",
        "rationale": "Gaps I1 and J3: finger joints have no measured damping, and PIP, DIP and MCP abduction no stiffness.",
        "evidence": ["reports/D2/D2_REPORT.md", "reports/D2/source_checks.json", SOURCE, v1["changes"][0]["source_file"]],
        "limitations": "Stiffness and damping were measured in one study, with inertias its authors calculated. Springs are "
                       "linear with neutral at 0 deg. Phalanx inertias are parameters of a published model. Thumb, wrist and "
                       "forearm keep their values.",
        "inertia_order": v1["inertia_order"], "changes": changes}
    (PATCH_DIR / "finger_dynamics_v2.yaml").write_text(
        "# GENERATED by scripts/d2_derive_finger_dynamics.py - do not edit numbers by hand.\n"
        + yaml.safe_dump(patch, sort_keys=False, allow_unicode=True, width=110), encoding="utf-8", newline="\n")
    for name, patches in (("old", REFERENCE_V1), ("new", (*REFERENCE_V1, "finger_dynamics_v2"))):
        m = build_biohand_model(patches).model
        for joint, out in joints.items():
            j, dof = m.joint(joint).id, int(m.joint(joint).dofadr[0])
            k = float(np.ravel(m.jnt_stiffness[j])[0])     # springs only; relaxed muscles can add to this
            i = joint_inertia(m, joint) + float(m.dof_armature[dof])
            hz, ratio = oscillation(k, float(m.dof_damping[dof]), i) if k > 0 else (0.0, float("inf"))
            out[f"model_{name}_hz"], out[f"model_{name}_ratio"] = round(hz, 2), round(ratio, 2) if np.isfinite(ratio) else None
    c = two_pulps()
    r = np.linspace(0.3, 1.0, 8) * c.solimp[2]
    checks = {"joints": joints, "pulp_contact": {
        "stiffness_scale_N_per_m": round(c.stiffness_scale, 1), "damping_scale_Ns_per_m": round(c.damping_scale, 3),
        "solimp": [round(float(v), 6) for v in c.solimp], "compression_of_both_pulps_mm": [round(float(v) * 1e3, 2) for v in r],
        "measured_law_N": [round(float(v), 2) for v in pulp_force(r / 2)], "model_N": [round(float(v), 2) for v in fitted_force(r, c)],
        "impedance": [round(float(v), 3) for v in impedance(r, c.solimp)]}}
    out_dir = ROOT / "reports" / "D2"
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "source_checks.json").write_text(json.dumps(checks, indent=1) + "\n", encoding="utf-8", newline="\n")
    for joint, out in joints.items():
        print(joint, *out.values())


if __name__ == "__main__":
    main()
