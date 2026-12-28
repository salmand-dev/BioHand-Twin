"""Derive patch hypothenar_v1 from Mirakhorlo et al. 2016, with decision rules fixed before the first run.

Rules (written 2026-11-07, before running):
  R1 Point labels. A point labelled as an insertion on the proximal phalanx of digit V (PP5) must lie on that bone:
     its projection on the MCP5-PIP5 segment must fall within [-0.15, 1.15] of the segment length, and the origin must
     not. If the labelled insertion fails and the labelled origin passes, the labels are treated as swapped and this is
     recorded. If both or neither pass, the muscle is not added.
  R2 Expected actions (Gray 1918, p. 464): ADM and FDM "abduct the little finger from the ring finger and assist in
     flexing the proximal phalanx". In model signs: mcp5_flexion_r > 0 and mcp5_abduction_r < 0 at the neutral pose.
     A muscle that fails is not added.
  R3 No duplicate. If UI_UB5_r has the same signs as the mapped ADM at mcp5_flexion_r and mcp5_abduction_r and both
     magnitudes within a factor of 2, UI_UB5_r is taken to represent ADM and ADM is not added. Otherwise ADM is added
     and UI_UB5_r is recorded as having no anatomical counterpart (Gray 1918, p. 465).
  R4 ODM inserts on metacarpal V, which is rigid with the palm in this model, so it crosses no joint: not added.

Mapping specimen -> model, per bone (as for the thumb):
  palm: least-squares similarity over the same 6 joint centres;
  PP5: MCP5 centre -> PIP5 centre gives the bone axis and scale; the MCP5 flexion axis, oriented so that positive
  rotation flexes in each frame, fixes the roll.
Force = PCSA x specific tension; lengthrange by the same geometric rule as the other patches.
Writes data/patches/hypothenar_v1.yaml and reports/M2/hypothenar_derivation.json.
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
sys.path.insert(0, str(ROOT / "scripts"))

from fix_derive_thumb_intrinsics import similarity
from p4_derive_muscle_fixes import SEED, extremes, spanned_joints

from simulation.kinematic_semantics import hand_frame
from simulation.muscles import moment_arm_matrix
from simulation.myosim_source import build_myohand
from simulation.patches import LENGTHRANGE_METHOD, Patch

SOURCE = "data/sources/mirakhorlo2016_hypothenar.yaml"
BASE_PATCHES = ("wrist_rom_v1", "muscle_fixes_v1", "limit_stiffness_v1", "thumb_intrinsics_v1", "passive_stiffness_v1")
ON_BONE = (-0.15, 1.15)
SPECIMEN_PALMAR = np.array([0.0, 0.0, -1.0])     # Z is dorsal in the specimen frame
FACTOR = 2.0


def frame(along: np.ndarray, axis: np.ndarray, palmar: np.ndarray) -> np.ndarray:
    """Right-handed bone frame: e1 along the bone, e3 the flexion axis oriented so positive rotation moves palmar."""
    e1 = along / np.linalg.norm(along)
    e3 = axis - axis.dot(e1) * e1
    e3 /= np.linalg.norm(e3)
    if np.cross(e3, e1).dot(palmar) < 0:
        e3 = -e3
    return np.column_stack([e1, np.cross(e3, e1), e3])


def on_bone(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    return float((p - a).dot(b - a) / (b - a).dot(b - a))


def base_model() -> tuple[mujoco.MjModel, np.ndarray]:
    up = build_myohand("fragment")
    ranges = up.model.jnt_range.copy()
    for pid in BASE_PATCHES:
        Patch.load(pid).apply(up.spec)
    return up.spec.compile(), ranges


def main() -> None:
    src = yaml.safe_load((ROOT / SOURCE).read_text(encoding="utf-8"))
    m, upstream_ranges = base_model()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    anchor = {j: d.xanchor[m.joint(j).id].copy() for j in ("flexion_r", "cmc_flexion_r", "mcp5_flexion_r", "pm5_flexion_r")}
    piv = {k: np.array(v, dtype=float) * 1e-3 for k, v in src["joint_pivots_mm"].items()}

    palm_src = np.array([piv[k] for k in ("wrist", "cmc1", "mcp2", "mcp3", "mcp4", "mcp5")])
    palm_dst = np.array([anchor["flexion_r"], anchor["cmc_flexion_r"],
                         *(d.xpos[m.body(b).id] for b in ("2proxph_r", "3proxph_r", "4proxph_r", "5proxph_r"))])
    s_palm, r_palm, t_palm = similarity(palm_src, palm_dst)
    res = np.linalg.norm(s_palm * palm_src @ r_palm.T + t_palm - palm_dst, axis=1)

    hf = hand_frame(m, d)
    model_palmar = -np.asarray(hf.dorsal, dtype=float)
    f_s = frame(piv["pip5"] - piv["mcp5"], np.array(src["mcp5_flexion_axis"], dtype=float), SPECIMEN_PALMAR)
    f_m = frame(anchor["pm5_flexion_r"] - anchor["mcp5_flexion_r"], d.xaxis[m.joint("mcp5_flexion_r").id],
                model_palmar)
    s_pp = float(np.linalg.norm(anchor["pm5_flexion_r"] - anchor["mcp5_flexion_r"])
                 / np.linalg.norm(piv["pip5"] - piv["mcp5"]))
    r_pp = f_m @ f_s.T

    def local(body: str, world: np.ndarray) -> list[float]:
        b = m.body(body).id
        return [round(float(x), 6) for x in d.xmat[b].reshape(3, 3).T @ (world - d.xpos[b])]

    decisions: dict[str, Any] = {}
    changes: list[dict[str, Any]] = []
    for name in ("ADM_r", "FDM_r"):
        pts = src["muscles"][name]["table7_points"]
        ins = np.array(pts["I"]["mm"], dtype=float) * 1e-3
        org = np.array(pts["O"]["mm"], dtype=float) * 1e-3
        t_ins, t_org = on_bone(ins, piv["mcp5"], piv["pip5"]), on_bone(org, piv["mcp5"], piv["pip5"])
        ins_ok, org_ok = ON_BONE[0] <= t_ins <= ON_BONE[1], ON_BONE[0] <= t_org <= ON_BONE[1]
        rule1 = {"t_labelled_insertion": round(t_ins, 3), "t_labelled_origin": round(t_org, 3)}
        if ins_ok and not org_ok:
            rule1["result"] = "labels consistent"
        elif org_ok and not ins_ok:
            rule1["result"] = "labels swapped in Table 7; corrected"
            ins, org = org, ins
        else:
            decisions[name] = {"R1": {**rule1, "result": "ambiguous"}, "added": False}
            continue
        origin_w = s_palm * r_palm @ org + t_palm
        insert_w = anchor["mcp5_flexion_r"] + s_pp * r_pp @ (ins - piv["mcp5"])
        decisions[name] = {"R1": rule1}
        changes.append({"field": "add_muscle", "actuator": name, "name": src["muscles"][name]["name"],
                        "source_file": SOURCE, "source_muscle": name, "template_actuator": "OP_r",
                        "force_N": round(src["muscles"][name]["pcsa_mm2"] * src["specific_tension"]["value_N_per_mm2"], 6),
                        "path": [{"body": "thirdmc_r", "pos_m": local("thirdmc_r", origin_w)},
                                 {"body": "5proxph_r", "pos_m": local("5proxph_r", insert_w)}],
                        "lengthrange_m": [0.01, 0.2], "derivation": LENGTHRANGE_METHOD})

    # Moment arms at the neutral pose with the candidates added (rules R2 and R3).
    spec = build_myohand("fragment").spec
    for pid in BASE_PATCHES:
        Patch.load(pid).apply(spec)
    Patch("candidates", {"changes": changes}).apply(spec)
    mc = spec.compile()
    dc = mujoco.MjData(mc)
    mujoco.mj_forward(mc, dc)
    r = moment_arm_matrix(mc, dc)
    dof = {j: int(mc.jnt_dofadr[mc.joint(j).id]) for j in ("mcp5_flexion_r", "mcp5_abduction_r")}
    arms = {a: {j: round(float(r[mc.actuator(a).id, k]) * 1e3, 3) for j, k in dof.items()}
            for a in [c["actuator"] for c in changes] + ["UI_UB5_r"]}
    keep = []
    for ch in changes:
        a = ch["actuator"]
        ok = arms[a]["mcp5_flexion_r"] > 0 and arms[a]["mcp5_abduction_r"] < 0
        decisions[a]["R2"] = {"moment_arms_mm": arms[a], "expected": "mcp5_flexion_r > 0, mcp5_abduction_r < 0",
                              "result": "pass" if ok else "fail"}
        if ok:
            keep.append(ch)
    adm_dup = False
    if "ADM_r" in arms:
        ui, adm = arms["UI_UB5_r"], arms["ADM_r"]
        same = all(np.sign(ui[j]) == np.sign(adm[j]) and adm[j] != 0
                   and 1 / FACTOR <= abs(ui[j]) / abs(adm[j]) <= FACTOR for j in dof)
        adm_dup = bool(same)
        decisions["ADM_r"]["R3"] = {"UI_UB5_r_mm": ui, "ADM_r_mm": adm,
                                    "result": "UI_UB5 represents ADM: not added" if same else
                                    "UI_UB5 differs from ADM: ADM added, UI_UB5 has no anatomical counterpart"}
    if adm_dup:
        keep = [c for c in keep if c["actuator"] != "ADM_r"]
    for name, decision in decisions.items():
        decision["added"] = any(c["actuator"] == name for c in keep)
    decisions["ODM_r"] = {"R4": "inserts on metacarpal V, rigid with the palm in this model; crosses no joint",
                          "added": False}

    # Lengthrange for what is kept.
    spec = build_myohand("fragment").spec
    for pid in BASE_PATCHES:
        Patch.load(pid).apply(spec)
    Patch("kept", {"changes": keep}).apply(spec)
    mk = spec.compile()
    rng = np.random.default_rng(SEED)
    span = spanned_joints(mk, upstream_ranges, rng)
    for ch in keep:
        a = mk.actuator(ch["actuator"]).id
        lo, hi = extremes(mk, a, np.flatnonzero(span[a]), upstream_ranges, rng)
        ch["lengthrange_m"] = [round(float(lo), 6), round(float(hi), 6)]

    patch = {
        "patch_id": "hypothenar_v1", "version": 1, "status": "provisional",
        "classification": "literature-derived, mapped by rule; one specimen; not validated as a physiological model",
        "approved_by": "project owner ('start M2', 2026-11-07)",
        "rationale": ("Gap M2: hypothenar muscles are absent from MyoHand, MoBL-ARMS and 2nd-Hand. Geometry and PCSA "
                      "come from Mirakhorlo et al. 2016; decisions follow the rules in scripts/m2_derive_hypothenar.py."),
        "evidence": ["reports/M2/hypothenar_derivation.json", SOURCE],
        "changes": keep,
    }
    text = "# GENERATED by scripts/m2_derive_hypothenar.py - do not edit numbers by hand.\n"
    text += yaml.safe_dump(patch, sort_keys=False, width=110)
    (ROOT / "data" / "patches" / "hypothenar_v1.yaml").write_text(text, encoding="utf-8", newline="\n")
    out = {"mapping": {"palm_scale": round(s_palm, 4), "palm_rms_mm": round(float(np.sqrt((res**2).mean())) * 1e3, 2),
                       "pp5_scale": round(s_pp, 4)},
           "decisions": decisions, "added": [c["actuator"] for c in keep]}
    (ROOT / "reports" / "M2").mkdir(parents=True, exist_ok=True)
    (ROOT / "reports" / "M2" / "hypothenar_derivation.json").write_text(json.dumps(out, indent=1) + "\n",
                                                                         encoding="utf-8", newline="\n")
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
