"""N2 step 2 (local): fit the extracted BodyParts3D meshes to the model and bind each muscle to its MuJoCo paths.

Input: the ``n2_meshes.npz`` returned by notebooks/N2_anatomical_meshes_colab.ipynb (meshes are never committed), and
optionally its ``n2_nerves.npz``, used here only for the first metacarpal, which the BodyParts3D extract lacks.
Output:
* godot_app/local_assets/anatomy_shapes.json (gitignored): bound bellies and tendons for the viewer.
* reports/N2/fit_report.json: numbers only (registration, source pose, tendon radii, distortion); no geometry.

Rules. The first version (2026-11-17) fixed its rules before its first run. This one (2026-12-25) was revised after
looking at the rendered result and its distortion numbers, so its constants are tuned by eye for display.
* Source pose, forearm and wrist: pronation-supination is the angle (5 deg grid, within the joint range) at which
  radius and ulna together fit best; wrist flexion and deviation (1 deg grid, within range) make the hand
  transform's rotation closest to the forearm's.
* Source pose, fingers and thumb (``estimate_digits``): the angles at which the model's flexor and extensor paths run
  closest to the source tendons. Assumption: DIP angle = DIP_PER_PIP x PIP angle. This is another body's resting
  pose, so an angle may lie up to SOURCE_SLACK_DEG outside the model's joint range (listed in the report). It only
  places the meshes; it is never simulated.
* Registration: one similarity transform for the forearm (radius, ulna) and one for the rigid hand block (8 carpals
  and metacarpals II-V), each by paired ICP onto the model's bone meshes at the source pose (simulation/mesh_fit.py).
  Muscles in a forearm region move with the forearm transform; hand muscles with the hand transform.
* A mesh whose centroid lies more than OUTSIDE_LIMB_MM from every bone of its segment is outside the limb. If its
  mirror image in the body's median plane lies within MIRRORED_WITHIN_MM of such a bone, it is the left-side muscle:
  the image is used and the report says so. Otherwise it is left out.
* Belly and tendon (simulation/tissue_shape.py): the thick part of the source mesh, resurfaced, is the belly. The
  tendon is a round tube on the computed path, with the cross-section area measured on the mesh's thin part.
* Several actuators in one muscle: one belly on the mean of their paths and one tendon per path, except the
  lumbricals and interossei (ONE_BELLY_PER_PATH), which have one belly per actuator.
* Binding: at the source pose, then moved to the neutral pose (qpos0) by the placement rule and bound again there.
  Each path's frame has a reference fixed in the body where it starts and one in the body where it ends (twist rule
  in simulation/mesh_fit.py), the end reference chosen so that the twist is zero in the neutral pose.

Usage: .venv/Scripts/python.exe scripts/n2_fit_meshes.py --meshes <path>/n2_meshes.npz --nerves <path>/n2_nerves.npz
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import yaml
from scipy import ndimage
from scipy.optimize import linear_sum_assignment, minimize
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from biomechanics.frames import MJ_TO_GODOT, mujoco_to_godot_pos
from simulation import tissue_shape as ts
from simulation.api import BioHandSession
from simulation.mesh_fit import (
    Similarity,
    default_ref,
    similarity_icp_pairs,
    vertex_normals,
)

OUT_ASSET = ROOT / "godot_app" / "local_assets" / "anatomy_shapes.json"
OUT_REPORT = ROOT / "reports" / "N2" / "fit_report.json"
FOREARM = ("radius_r", "ulna_r")
HAND = ("scaphoid_r", "lunate_r", "triquetrum_r", "pisiform_r", "trapezium_r", "trapezoid_r", "capitate_r",
        "hamate_r", "secondmc_r", "thirdmc_r", "fourthmc_r", "fifthmc_r")
HAND_BODY = "thirdmc_r"                 # carries the rigid hand block in the model
OUTSIDE_LIMB_MM = 100.0
MIRRORED_WITHIN_MM = 25.0
#: resurfacing, in source units (mm): voxel size, opening radius (thicker is belly), smoothing, surface step (voxels)
REMESH = {"forearm": {"voxel": 1.0, "open": 2.2, "sigma": 1.3, "step": 2},
          "hand": {"voxel": 0.5, "open": 0.8, "sigma": 0.7, "step": 3}}
ONE_BELLY_PER_PATH = ("lumbricals", "dorsal_interossei", "palmar_interossei")
ACROSS_FOREARM = ("pronator_quadratus",)
TENDON_RADIUS_M = (0.0005, 0.003)       # a measured tendon radius outside this range is set to its limit
RING_M, OVERLAP_M, MERGE_M, MIN_TENDON_M = 0.004, 0.03, 0.06, 0.004
ATTRIBUTION = "BodyParts3D, (c) The Database Center for Life Science licensed under CC Attribution 4.0 International"


def model_bones(session: BioHandSession) -> dict[str, np.ndarray]:
    """Bone mesh vertices per body at the current state, in Godot coordinates (m)."""
    m, d = session.model, session.data
    mujoco.mj_forward(m, d)
    out: dict[str, list[np.ndarray]] = {}
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        mid = int(m.geom_dataid[g])
        v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
        world = d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T
        out.setdefault(m.body(int(m.geom_bodyid[g])).name, []).append(world @ MJ_TO_GODOT.T)
    return {k: np.vstack(v) for k, v in out.items()}


def origin_body(m: mujoco.MjModel, actuator: str) -> str:
    """Body of the first site of the actuator's tendon path."""
    t = int(m.actuator_trnid[m.actuator(actuator).id, 0])
    for w in range(m.tendon_adr[t], m.tendon_adr[t] + m.tendon_num[t]):
        if m.wrap_type[w] == mujoco.mjtWrap.mjWRAP_SITE:
            return m.body(int(m.site_bodyid[int(m.wrap_objid[w])])).name
    raise ValueError(f"{actuator}: tendon has no site")


def _segment_fit(session: BioHandSession, meshes: dict[str, np.ndarray], names: tuple[str, ...]) -> Similarity:
    bones = model_bones(session)
    return similarity_icp_pairs([(meshes[f"bone:{b}|v"].astype(float), bones[b]) for b in names
                                 if f"bone:{b}|v" in meshes])


def _grid(lo: float, hi: float, step_deg: float) -> np.ndarray:
    a, b = np.degrees([lo, hi])
    return np.radians(np.arange(np.ceil(a / step_deg) * step_deg, b + 1e-9, step_deg))


def estimate_pose(session: BioHandSession, meshes: dict[str, np.ndarray]) -> tuple[dict[str, float], dict[str, Any]]:
    """Joint angles (rad) of the source body: see the module docstring. Fingers and thumb stay at qpos0."""
    m, d = session.model, session.data
    rng = {j: m.jnt_range[m.joint(j).id] for j in ("pro_sup_r", "flexion_r", "deviation_r")}
    rms = {}
    for a in _grid(rng["pro_sup_r"][0], rng["pro_sup_r"][1], 5.0):
        session.reset({"pro_sup_r": float(a)})
        rms[float(a)] = _segment_fit(session, meshes, FOREARM).rms
    ps = min(rms, key=rms.__getitem__)
    session.reset({"pro_sup_r": ps})
    fa = _segment_fit(session, meshes, FOREARM)
    hand = _segment_fit(session, meshes, HAND)
    hb = m.body(HAND_BODY).id
    r0 = d.xmat[hb].reshape(3, 3).copy()
    best: tuple[float, float, float] | None = None
    for fl in _grid(rng["flexion_r"][0], rng["flexion_r"][1], 1.0):
        for dv in _grid(rng["deviation_r"][0], rng["deviation_r"][1], 1.0):
            d.qpos[m.jnt_qposadr[m.joint("flexion_r").id]] = fl
            d.qpos[m.jnt_qposadr[m.joint("deviation_r").id]] = dv
            mujoco.mj_kinematics(m, d)
            # the hand block is rigid: its source->model rotation moves with the hand body (MuJoCo frame -> Godot
            # frame is a fixed rotation, so the relative rotation between poses carries over)
            g = _godot_rotation(d.xmat[hb].reshape(3, 3) @ r0.T)
            ang = float(Rotation.from_matrix(fa.rotation.T @ g @ hand.rotation).magnitude())
            if best is None or ang < best[0]:
                best = (ang, float(fl), float(dv))
    assert best is not None
    pose = {"pro_sup_r": ps, "flexion_r": best[1], "deviation_r": best[2]}
    info = {"angles_deg": {k: round(float(np.degrees(v)), 1) for k, v in pose.items()},
            "at_range_limit": [k for k, v in pose.items() if np.isclose(v, rng[k][0]) or np.isclose(v, rng[k][1])],
            "forearm_rms_mm_by_pro_sup_deg": {round(float(np.degrees(a))): round(1000 * r, 2) for a, r in rms.items()},
            "residual_hand_forearm_rotation_deg": round(float(np.degrees(best[0])), 1)}
    return pose, info


DIGIT_JOINTS = {str(d): (f"mcp{d}_flexion_r", f"mcp{d}_abduction_r", f"pm{d}_flexion_r") for d in (2, 3, 4, 5)}
SOURCE_SLACK_DEG = 25.0
DIP_PER_PIP = 2.0 / 3.0                 # assumption for the source pose only: the tendons barely constrain the DIP
THUMB_JOINTS = ("cmc_flexion_r", "cmc_abduction_r", "mp_flexion_r", "ip_flexion_r")
FINGER_TENDONS = {"flexor_digitorum_superficialis": "FDS{}_r", "flexor_digitorum_profundus": "FDP{}_r",
                  "extensor_digitorum": "EDC{}_r"}
LITTLE_FINGER_TENDON = {"extensor_digiti_minimi": "EDM_r"}
THUMB_TENDONS = {"flexor_pollicis_longus": "FPL_r", "extensor_pollicis_longus": "EPL_r"}


def _paths_now(session: BioHandSession, names: list[str]) -> dict[str, np.ndarray]:
    """The named actuators' paths at the current qpos, in Godot coordinates."""
    m, d = session.model, session.data
    mujoco.mj_kinematics(m, d)
    mujoco.mj_comPos(m, d)
    mujoco.mj_tendon(m, d)
    pts = d.wrap_xpos.reshape(-1, 3)
    out = {}
    for name in names:
        t = int(m.actuator_trnid[m.actuator(name).id, 0])
        out[name] = pts[d.ten_wrapadr[t]:d.ten_wrapadr[t] + d.ten_wrapnum[t]] @ MJ_TO_GODOT.T
    return out


def source_range(m: mujoco.MjModel, joint: str) -> np.ndarray:
    """Bounds (rad) for a digit joint of the source body: the model's range, widened by SOURCE_SLACK_DEG."""
    slack = np.radians(SOURCE_SLACK_DEG)
    return np.asarray(m.jnt_range[m.joint(joint).id] + np.array([-slack, slack]))


def set_source_pose(session: BioHandSession, pose: dict[str, float]) -> None:
    """Put the skeleton in the source body's pose, for geometry only. The session refuses angles outside the joint
    ranges; the source's digits may lie up to SOURCE_SLACK_DEG outside, so those are written to qpos directly."""
    m, d = session.model, session.data
    rng = {j: m.jnt_range[m.joint(j).id] for j in pose}
    session.reset({j: float(np.clip(a, *rng[j])) for j, a in pose.items()})
    for j, a in pose.items():
        d.qpos[m.jnt_qposadr[m.joint(j).id]] = a
    mujoco.mj_forward(m, d)


def _dense(path: np.ndarray, step: float = 0.002) -> np.ndarray:
    cum = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])
    at = np.linspace(0.0, cum[-1], max(2, int(cum[-1] / step)))
    return np.column_stack([np.interp(at, cum, path[:, k]) for k in range(3)])


def _trimmed_mean(x: np.ndarray, share: float = 0.9) -> float:
    k = max(1, int(share * len(x)))
    return float(np.partition(x, k - 1)[:k].mean())


def estimate_digits(session: BioHandSession, pose: dict[str, float], meshes: dict[str, np.ndarray],
                    hand: Similarity) -> tuple[dict[str, float], dict[str, Any]]:
    """Finger and thumb angles (rad) of the source body, with the wrist held at ``pose``.

    The source has no phalanges here, so the angles are those at which the model's own flexor and extensor paths run
    closest to the source tendons beyond the metacarpal heads (mean distance, both ways, best 90 %). The thumb also
    uses the first metacarpal bone when it is available. Bounds: the joint ranges, widened by SOURCE_SLACK_DEG
    because this is another body's resting pose (used only to place its meshes, never simulated)."""
    m, d = session.model, session.data
    session.reset(pose)
    bones = model_bones(session)
    centre = bones["capitate_r"].mean(0)
    axis = bones["thirdmc_r"][np.argmax(np.linalg.norm(bones["thirdmc_r"] - centre, axis=1))] - centre
    reach = float(np.linalg.norm(axis))
    axis /= reach
    src = {mus: hand.apply(meshes[f"muscle:{mus}|v"].astype(float))
           for mus in (*FINGER_TENDONS, *LITTLE_FINGER_TENDON, *THUMB_TENDONS) if f"muscle:{mus}|v" in meshes}
    far = {mus: v[(v - centre) @ axis > reach + 0.004] for mus, v in src.items()
           if mus in FINGER_TENDONS or mus in LITTLE_FINGER_TENDON}
    adr = {j: int(m.jnt_qposadr[m.joint(j).id]) for js in (*DIGIT_JOINTS.values(), THUMB_JOINTS) for j in js}
    adr |= {f"md{k}_flexion_r": int(m.jnt_qposadr[m.joint(f"md{k}_flexion_r").id]) for k in DIGIT_JOINTS}
    rng = {j: source_range(m, j) for j in adr}
    angles = {j: float(np.clip(np.radians(25.0) if "flexion" in j and j[:2] in ("mc", "pm", "md") else 0.0, *rng[j]))
              for j in adr}

    def set_angles(js: tuple[str, ...], x: np.ndarray) -> float:
        over = 0.0
        for j, a in zip(js, x, strict=True):
            b = float(np.clip(a, *rng[j]))
            over += abs(float(a) - b)
            d.qpos[adr[j]] = b
            if j.startswith("pm"):
                d.qpos[adr[f"md{j[2]}_flexion_r"]] = DIP_PER_PIP * b
        return over
    for j, a in angles.items():
        d.qpos[adr[j]] = a
    info: dict[str, Any] = {"mean_distance_mm": {}}
    all_paths = [f.format(k) for f in FINGER_TENDONS.values() for k in DIGIT_JOINTS]
    for _ in range(3 if far else 0):
        now = {n: _dense(p) for n, p in _paths_now(session, all_paths).items()}
        owner = {mus: np.argmin([cKDTree(now[FINGER_TENDONS[mus].format(k)]).query(v)[0] for k in DIGIT_JOINTS], axis=0)
                 for mus, v in far.items() if len(v) and mus in FINGER_TENDONS}
        for i, (digit, js) in enumerate(DIGIT_JOINTS.items()):
            targets = {FINGER_TENDONS[mus].format(digit): far[mus][o == i] for mus, o in owner.items()}
            if digit == "5":
                targets |= {n: far[mus] for mus, n in LITTLE_FINGER_TENDON.items() if mus in far}
            targets = {n: v for n, v in targets.items() if len(v) >= 8}
            trees = {n: cKDTree(v) for n, v in targets.items()}
            if not targets:
                continue

            def finger_cost(x: np.ndarray, js: tuple[str, ...] = js, targets: dict[str, np.ndarray] = targets,
                            trees: dict[str, cKDTree] = trees) -> float:
                over = set_angles(js, x)
                total = 0.0
                for n, path in _paths_now(session, list(targets)).items():
                    p = _dense(path)
                    beyond = p[(p - centre) @ axis > reach + 0.004]
                    total += _trimmed_mean(cKDTree(p).query(targets[n])[0])
                    total += _trimmed_mean(trees[n].query(beyond)[0]) if len(beyond) else 0.05
                return 1000 * total / (2 * len(targets)) + 50 * over
            best = minimize(finger_cost, [d.qpos[adr[j]] for j in js], method="Nelder-Mead",
                            options={"maxiter": 160, "xatol": 0.005, "fatol": 0.005,
                                     "initial_simplex": _simplex([d.qpos[adr[j]] for j in js], 0.35)})
            set_angles(js, best.x)
            info["mean_distance_mm"][digit] = round(float(finger_cost(best.x)), 2)
            for j in (*js, f"md{digit}_flexion_r"):
                angles[j] = float(d.qpos[adr[j]])
    thumb = {THUMB_TENDONS[mus]: v for mus, v in src.items() if mus in THUMB_TENDONS}
    mc1 = hand.apply(meshes["bone:firstmc_r|v"].astype(float)) if "bone:firstmc_r|v" in meshes else None
    if thumb and mc1 is not None:
        b = m.body("firstmc_r").id
        local = (bones["firstmc_r"] - d.xpos[b] @ MJ_TO_GODOT.T) @ _godot_rotation(d.xmat[b].reshape(3, 3))
        head = mc1[np.argmax(np.linalg.norm(mc1 - centre, axis=1))]
        near = {n: v[np.linalg.norm(v - centre, axis=1) > np.linalg.norm(head - centre)] for n, v in thumb.items()}

        def thumb_cost(x: np.ndarray) -> float:
            over = set_angles(THUMB_JOINTS, x)
            total = 0.0
            for n, path in _paths_now(session, list(near)).items():
                total += _trimmed_mean(cKDTree(_dense(path)).query(near[n])[0])
            bone = local @ _godot_rotation(d.xmat[b].reshape(3, 3)).T + d.xpos[b] @ MJ_TO_GODOT.T
            total += 2 * _trimmed_mean(cKDTree(bone).query(mc1)[0])
            cost = 1000 * total / (len(near) + 2)
            return cost + 50 * over
        starts = [(a, c) for a in (-0.4, 0.0, 0.4) for c in (-0.25, 0.25)]
        results = [minimize(thumb_cost, [a, c, 0.0, -0.2], method="Nelder-Mead",
                            options={"maxiter": 160, "xatol": 0.005, "fatol": 0.005,
                                     "initial_simplex": _simplex([a, c, 0.0, -0.2], 0.3)}) for a, c in starts]
        best = min(results, key=lambda r: float(r.fun))
        set_angles(THUMB_JOINTS, best.x)
        info["mean_distance_mm"]["thumb"] = round(float(best.fun), 2)
        for j in THUMB_JOINTS:
            angles[j] = float(d.qpos[adr[j]])
    else:
        info["thumb"] = "not estimated: no first metacarpal in the source (left at qpos0)"
        for j in THUMB_JOINTS:
            angles[j] = 0.0
    info["angles_deg"] = {j: round(float(np.degrees(a)), 1) for j, a in angles.items()}
    info["at_search_limit"] = [j for j, a in angles.items() if np.isclose(a, rng[j], atol=1e-3).any()]
    info["outside_model_range"] = [j for j, a in angles.items()
                                   if not m.jnt_range[m.joint(j).id][0] - 1e-6 <= a <= m.jnt_range[m.joint(j).id][1] + 1e-6]
    return angles, info


def _simplex(x0: list[float], step: float) -> np.ndarray:
    x = np.array(x0, dtype=float)
    return np.vstack([x] + [x + step * e for e in np.eye(len(x))])


def _godot_rotation(r_mujoco: np.ndarray) -> np.ndarray:
    """A rotation expressed in MuJoCo axes, re-expressed in Godot axes."""
    c = np.array([mujoco_to_godot_pos(e) for e in np.eye(3)]).T     # columns: images of the MuJoCo axes
    return c @ r_mujoco @ c.T


def insertion_body(m: mujoco.MjModel, actuator: str) -> str:
    """Body of the last site of the actuator's tendon path."""
    t = int(m.actuator_trnid[m.actuator(actuator).id, 0])
    for w in reversed(range(m.tendon_adr[t], m.tendon_adr[t] + m.tendon_num[t])):
        if m.wrap_type[w] == mujoco.mjtWrap.mjWRAP_SITE:
            return m.body(int(m.site_bodyid[int(m.wrap_objid[w])])).name
    raise ValueError(f"{actuator}: tendon has no site")


def _rot(frame: dict[str, Any], body: str) -> np.ndarray:
    return np.asarray(Rotation.from_quat(frame["bodies_godot"][body]["quat_xyzw"]).as_matrix())


def _references(frame: dict[str, Any], paths: list[np.ndarray], starts: list[str], ends: list[str],
                ref_local: list[np.ndarray] | None = None, ref_world: np.ndarray | None = None
                ) -> tuple[list[np.ndarray], list[np.ndarray], list[np.ndarray], list[np.ndarray]]:
    """World and body-local frame references at both ends of each curve. New references (``ref_local`` None) are
    chosen so that the twist is zero in this frame's pose; ``ref_world`` sets the start reference."""
    refs, refs_end, loc, loc_end = [], [], [], []
    for k, (path, b0, b1) in enumerate(zip(paths, starts, ends, strict=True)):
        if ref_local is not None:
            ref = _rot(frame, b0) @ ref_local[k]
        else:
            ref = default_ref(ts.curve_frames(path)[2][0]) if ref_world is None else ref_world
        _, _, t, n, _ = ts.curve_frames(path, ref)
        ref_end = np.cross(n[-1], t[-1])                  # t x (n x t) = n: zero twist here
        refs.append(ref)
        refs_end.append(ref_end)
        loc.append(_rot(frame, b0).T @ ref)
        loc_end.append(_rot(frame, b1).T @ ref_end)
    return refs, refs_end, loc, loc_end


def _belly_solids(src: np.ndarray, faces: np.ndarray, seg: str, count: int
                  ) -> tuple[list[tuple[np.ndarray, np.ndarray]], np.ndarray, dict[str, Any]]:
    """Belly surfaces (source units), the centres of the thin-part (tendon) voxels, and their numbers."""
    par = REMESH[seg]
    solid, origin = ts.solid_from_mesh(src, faces, par["voxel"])
    belly = ts.opening(solid, par["open"], par["voxel"])
    lab, n = ndimage.label(belly)
    size = np.bincount(lab.ravel())[1:] if n else np.zeros(0, dtype=int)
    if n == 0:
        return [], np.zeros((0, 3)), {"solid_ml": 0.0}
    keep = [int(k) + 1 for k in np.argsort(size)[::-1][:count] if size[k] >= 0.05 * size.max()]
    groups = [lab == k for k in keep] if count > 1 else [np.isin(lab, [k + 1 for k in np.nonzero(size >= 0.05 * size.max())[0]])]
    surfaces = [ts.belly_surface(g, origin, par["voxel"], par["sigma"], int(par["step"])) for g in groups]
    thin = solid & ~ndimage.binary_dilation(belly, iterations=1)
    return surfaces, origin + par["voxel"] * np.argwhere(thin), {
        "solid_ml": round(float(solid.sum()) * par["voxel"] ** 3 / 1000, 2),
        "belly_ml": round(sum(ts.mesh_volume(v, f) for v, f in surfaces) / 1000, 2)}


def _tendon_radius(thin: np.ndarray, paths: list[np.ndarray], voxel_m: float, after: float) -> tuple[float, float]:
    """(used, measured) tendon radius (m): from the median cross-section area of the source's thin part, in 10 mm
    slices along the nearest path beyond ``after`` (share of its length). Kept within TENDON_RADIUS_M."""
    area: list[float] = []
    if len(thin):
        dense = [_dense(q) for q in paths]
        dist = np.stack([cKDTree(q).query(thin)[0] for q in dense])
        for k, q in enumerate(dense):
            pts = thin[(dist.argmin(0) == k) & (dist[k] < 0.02)]
            if len(pts) == 0:
                continue
            share = cKDTree(q).query(pts)[1] / (len(q) - 1)
            length = ts.path_length(paths[k])
            bins = np.arange(after * length, length, 0.01)
            if len(bins) > 1:
                hist = np.histogram(share * length, bins)[0]
                area += [float(h) * voxel_m ** 3 / 0.01 for h in hist if h > 0]
    measured = float(np.sqrt(np.median(area) / np.pi)) if area else 0.0
    return float(np.clip(measured, *TENDON_RADIUS_M)), measured


def _tendon_tube(fr: ts.Frames, curve: int, axis_world: np.ndarray, start: float, end: float, radius: float,
                 distal: bool) -> tuple[ts.Tissue, np.ndarray] | None:
    """The tendon between a belly end and a path end. Inside the belly its centre follows the belly's axis; outside
    it returns to the computed path within MERGE_M. Its ends reach OVERLAP_M into the belly."""
    total = float(fr[1][-1])
    gap = total - end if distal else start
    if gap < MIN_TENDON_M:
        return None
    arc_ax = ts.project(axis_world, fr)
    order = np.argsort(arc_ax)
    q, t, n, b = ts.curve_at(fr, arc_ax[order])
    off = ts.to_local(axis_world[order] - q, t, n, b)[:, 1:]
    inside = min(OVERLAP_M, 0.3 * (end - start))
    lo, hi = (end - inside, total) if distal else (0.0, start + inside)
    arcs = np.linspace(lo, hi, max(4, int(np.ceil((hi - lo) / RING_M)) + 1))
    centre = np.column_stack([np.interp(arcs, arc_ax[order], off[:, k]) for k in (0, 1)])
    past = (arcs - end) if distal else (start - arcs)
    centre *= (1 - ts.smoothstep(past / min(MERGE_M, 0.8 * gap)))[:, None]
    tip = (total - arcs) if distal else arcs
    radii = radius * (1 + 0.6 * (1 - ts.smoothstep((past + 0.01) / 0.03))) * (0.7 + 0.3 * ts.smoothstep(tip / 0.006))
    return ts.tube(arcs, radii, centre, 1.0 if distal else 0.0, curve)


def mirror_left_mesh(v: np.ndarray, f: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """A mesh of the other side reflected in the body's median plane (x = 0 in BodyParts3D), winding restored."""
    return v * np.array([-1.0, 1.0, 1.0]), f[:, [0, 2, 1]]


def fit(meshes: dict[str, np.ndarray], pose: dict[str, float] | None = None
        ) -> tuple[dict[str, Any], dict[str, Any]]:
    """Fit and bind. ``pose`` (rad) is the source pose, digits included; None estimates it."""
    session = BioHandSession()
    m = session.model
    report: dict[str, Any] = {"description": __doc__.split("\n")[0], "registration": {}, "muscles": {},
                              "excluded": {}, "mirrored": {}}
    if pose is None:
        pose, report["source_pose"] = estimate_pose(session, meshes)
        session.reset(pose)
        digits, report["source_digits"] = estimate_digits(session, pose, meshes, _segment_fit(session, meshes, HAND))
        pose = {**pose, **digits}
    else:
        report["source_pose"] = {"angles_deg": {k: round(float(np.degrees(v)), 1) for k, v in pose.items()},
                                 "given": True}
    session.reset()
    neutral = session.frame(include_bodies=True, include_paths=True)
    ulna_bone = model_bones(session)["ulna_r"]
    set_source_pose(session, pose)
    frame = session.frame(include_bodies=True, include_paths=True)
    bones = model_bones(session)
    transforms: dict[str, Similarity] = {}
    for seg, names in (("forearm", FOREARM), ("hand", HAND)):
        pairs = [(meshes[f"bone:{b}|v"].astype(float), bones[b]) for b in names if f"bone:{b}|v" in meshes]
        if len(pairs) < len(names):
            report["registration"][seg] = {"missing_bones": [b for b in names if f"bone:{b}|v" not in meshes]}
        sim = similarity_icp_pairs(pairs)
        transforms[seg] = sim
        report["registration"][seg] = {**report["registration"].get(seg, {}), "bones": len(pairs),
                                       "scale": sim.scale, "rms_mm": 1000 * sim.rms}
    catalog = yaml.safe_load((ROOT / "data/anatomy/muscle_catalog.yaml").read_text(encoding="utf-8"))
    shapes = []
    for mus in catalog["muscles"]:
        key = f"muscle:{mus['id']}"
        acts = [a for p in mus["parts"] for a in p.get("actuators", [])]
        if f"{key}|v" not in meshes or not acts:
            continue
        seg = "forearm" if mus["region"].startswith("forearm") else "hand"
        src, f = meshes[f"{key}|v"].astype(float), meshes[f"{key}|f"].astype(np.int64)
        seg_bones = np.vstack([meshes[f"bone:{b}|v"] for b in (FOREARM if seg == "forearm" else HAND)
                               if f"bone:{b}|v" in meshes]).astype(float)

        def gap_mm(pts: np.ndarray, seg_bones: np.ndarray = seg_bones, seg: str = seg) -> float:
            return 1000 * transforms[seg].scale * float(np.min(np.linalg.norm(seg_bones - pts.mean(0), axis=1)))
        if gap_mm(src) > OUTSIDE_LIMB_MM:
            before = gap_mm(src)
            src, f = mirror_left_mesh(src, f)
            if gap_mm(src) > MIRRORED_WITHIN_MM:
                report["excluded"][mus["id"]] = f"outside the limb: centroid {before:.0f} mm from the nearest {seg} bone"
                continue
            report["mirrored"][mus["id"]] = (f"the source mesh lies on the left side ({before:.0f} mm away); its mirror "
                                             f"image lies {gap_mm(src):.0f} mm from the nearest {seg} bone and is used")
        shape, entry = _fit_muscle(m, mus, acts, seg, src, f, transforms[seg], frame, neutral, ulna_bone)
        if shape is None:
            report["excluded"][mus["id"]] = entry["reason"]
            continue
        report["muscles"][mus["id"]] = entry
        shapes.append(shape)
    asset = {"attribution": ATTRIBUTION, "licence": "CC BY 4.0", "status": "illustrative shape, not computed",
             "format": 2, "placement_rule": "simulation/tissue_shape.py", "units": "m (Godot axes)",
             "fitted_at_pose_deg": {k: round(float(np.degrees(v)), 1) for k, v in pose.items()}, "bound_at": "qpos0",
             "muscles": shapes}
    return asset, report


def _fit_muscle(m: mujoco.MjModel, mus: dict[str, Any], acts: list[str], seg: str, src: np.ndarray, f: np.ndarray,
                sim: Similarity, frame: dict[str, Any], neutral: dict[str, Any], ulna_bone: np.ndarray
                ) -> tuple[dict[str, Any] | None, dict[str, Any]]:
    """Belly surfaces and tendon tubes of one muscle, bound at qpos0."""
    separate = mus["id"] in ONE_BELLY_PER_PATH
    surfaces, thin, volumes = _belly_solids(src, f, seg, len(acts) if separate else 1)
    if not surfaces:
        return None, {"reason": "no belly found in the source mesh"}
    starts, ends = [origin_body(m, a) for a in acts], [insertion_body(m, a) for a in acts]
    src_paths = [np.array(frame["muscle_paths_godot"][a]) for a in acts]
    new_paths = [np.array(neutral["muscle_paths_godot"][a]) for a in acts]
    surfaces = [(sim.apply(v), g) for v, g in surfaces]
    guided = len(acts) > 1 and not separate
    guide_src = guide_new = 0.0
    if guided:
        # the guide reaches 20 mm past the belly (measured on a first, longer guide); tendons go on from there
        longest = 0.98 * min(ts.path_length(q) for q in src_paths)
        trial = ts.guide_path(src_paths, longest)
        reach = float(np.percentile(ts.project(surfaces[0][0], ts.curve_frames(trial)), 99.5))
        guide_src = min(longest, reach + 0.02)
        change = float(np.mean([ts.path_length(a) - ts.path_length(b) for a, b in zip(new_paths, src_paths, strict=True)]))
        guide_new = guide_src + change
        src_paths.append(ts.guide_path(src_paths, guide_src))
        new_paths.append(ts.guide_path(new_paths, guide_new))
        starts.append(starts[0])
        ends.append("radius_r" if seg == "forearm" else ends[0])
    # which belly follows which curve
    if separate:
        cost = np.array([[cKDTree(_dense(q)).query(v)[0].mean() for q in src_paths] for v, _ in surfaces])
        rows, cols = linear_sum_assignment(cost)
        owner = {int(r): int(c) for r, c in zip(rows, cols, strict=True)}
    else:
        owner = {0: len(src_paths) - 1}
    # start reference: the default, except for a muscle that runs across the forearm (its two bones turn about the
    # forearm's long axis, so that axis is the direction both ends keep)
    ref_world = None
    if mus["id"] in ACROSS_FOREARM:
        ref_world = np.linalg.svd(ulna_bone - ulna_bone.mean(0), full_matrices=False)[2][0]
        loc_axis = _rot(neutral, starts[0]).T @ ref_world
        ref_world = _rot(frame, starts[0]) @ loc_axis
    refs, refs_end, loc, loc_end = _references(frame, src_paths, starts, ends, ref_world=ref_world)
    src_curves = [ts.curve_frames(q, r, e) for q, r, e in zip(src_paths, refs, refs_end, strict=True)]
    r_end = [_rot(neutral, e) @ x for e, x in zip(ends, loc_end, strict=True)]
    refs0, refs0_end, ref_local, ref_end_local = _references(neutral, new_paths, starts, ends, ref_local=loc)
    moved = [ts.curve_frames(q, r, e) for q, r, e in zip(new_paths, refs0, r_end, strict=True)]
    rest = [ts.curve_frames(q, r, e) for q, r, e in zip(new_paths, refs0, refs0_end, strict=True)]
    change_all = np.array([ts.path_length(a) - ts.path_length(b) for a, b in zip(new_paths, src_paths, strict=True)])
    if guided:
        change_all[-1] = guide_new - guide_src                   # as at run time: the mean change of its paths
    used, measured = _tendon_radius(sim.apply(thin) if len(thin) else thin, src_paths[:len(acts)],
                                    REMESH[seg]["voxel"] * sim.scale, 0.55)
    parts: list[tuple[ts.Tissue, np.ndarray]] = []
    tendon: list[np.ndarray] = []
    belly_length = np.zeros(len(rest))
    distance, extents = [], {}
    for i, (v, g) in enumerate(surfaces):
        if i not in owner:
            continue
        k = owner[i]
        first, span, _ = ts.bind_belly(v, vertex_normals(v, g), src_curves[k], k)
        lengths = np.zeros(len(rest))
        lengths[k] = span[1] - span[0]
        v0, n0 = ts.place(first, moved, change_all, lengths)       # to the neutral pose, by the placement rule
        belly, (start, end), axis = ts.bind_belly(v0, n0, rest[k], k)
        belly_length[k] = end - start
        parts.append((belly, g))
        u = (belly.arc + belly.offset[:, 0] - start) / (end - start)
        tendon.append(np.maximum(ts.smoothstep((u - 0.86) / 0.14), ts.smoothstep((0.05 - u) / 0.05)))
        q, _, n_ax, b_ax = ts.curve_at(rest[k], axis[:, 0])
        world = q + n_ax * axis[:, 1:2] + b_ax * axis[:, 2:3]
        distance.append(np.linalg.norm(axis[:, 1:], axis=1))
        for j in (range(len(acts)) if guided else [k]):
            on = np.sort(ts.project(world[[0, -1]], rest[j]))
            half = 0.5 * (axis[1, 0] - axis[0, 0]) if len(axis) > 1 else 0.0
            for distal in (True, False):
                made = _tendon_tube(rest[j], j, world, float(on[0]) - half, float(on[1]) + half, used, distal)
                if made is not None:
                    parts.append(made)
                    tendon.append(np.ones(len(made[0].arc)))
        extents[acts[k] if k < len(acts) else "guide"] = {
            "belly_length_mm": round(1000 * float(end - start), 1), "path_length_mm": round(1000 * float(rest[k][1][-1]), 1)}
    tissue, faces = ts.merge(parts)
    entry = {"segment": seg, "actuators": acts, "vertices": len(tissue.arc), "faces": len(faces), "volumes": volumes,
             "tendon_radius_mm": {"measured": round(1000 * measured, 2), "used": round(1000 * used, 2)},
             "belly": extents, "belly_axis_to_path_mm": {
                 "median": round(1000 * float(np.median(np.concatenate(distance))), 1),
                 "max": round(1000 * float(np.max(np.concatenate(distance))), 1)}}
    shape = {"id": mus["id"], "name": mus["ta2"]["en"], "actuators": acts,
             "guide_length": round(guide_new, 6),
             "ref_bodies": starts, "ref_local": np.round(ref_local, 6).tolist(),
             "ref_end_bodies": ends, "ref_end_local": np.round(ref_end_local, 6).tolist(),
             "rest_length": [round(ts.path_length(q), 6) for q in new_paths], "belly_length": np.round(belly_length, 6).tolist(),
             "faces": faces.ravel().tolist(), "curve": tissue.curve.tolist(), "arc": np.round(tissue.arc, 6).tolist(),
             "gain": np.round(tissue.gain, 4).tolist(), "weight": np.round(tissue.weight, 4).tolist(),
             "offset": np.round(tissue.offset, 6).ravel().tolist(), "centre": np.round(tissue.centre, 6).ravel().tolist(),
             "normal": np.round(tissue.normal, 4).ravel().tolist(), "tendon": np.round(np.concatenate(tendon), 3).tolist()}
    return shape, entry


#: poses (deg) at which the display distortion is measured; all inside the joint ranges
STRETCH_POSES: dict[str, dict[str, float]] = {
    "pronation_89": {"pro_sup_r": 89.0}, "supination_89": {"pro_sup_r": -89.0},
    "wrist_flexion_69": {"flexion_r": 69.0}, "wrist_extension_69": {"flexion_r": -69.0},
    "ulnar_deviation_24": {"deviation_r": -24.0},
    "fist_80": {f"{j}{d}_flexion_r": 80.0 for j in ("mcp", "pm") for d in (2, 3, 4, 5)},
}


def curves_of(shape: dict[str, Any], frame: dict[str, Any]) -> tuple[list[ts.Frames], np.ndarray]:
    """The shape's curves (its paths, then its guide) and their length changes for one frame."""
    paths = [np.array(frame["muscle_paths_godot"][a]) for a in shape["actuators"]]
    rest = np.array(shape["rest_length"])
    change = np.array([ts.path_length(q) for q in paths]) - rest[:len(paths)]
    if shape["guide_length"] > 0:
        change = np.append(change, change.mean())
        paths.append(ts.guide_path(paths, shape["guide_length"] + change[-1]))
    refs = [_rot(frame, b) @ np.array(r) for b, r in zip(shape["ref_bodies"], shape["ref_local"], strict=True)]
    refs_end = [_rot(frame, b) @ np.array(r) for b, r in zip(shape["ref_end_bodies"], shape["ref_end_local"], strict=True)]
    return [ts.curve_frames(q, r, e) for q, r, e in zip(paths, refs, refs_end, strict=True)], change


def rebuild(shape: dict[str, Any], frame: dict[str, Any]) -> tuple[np.ndarray, np.ndarray]:
    """Python reference of godot_app/scripts/shape_skin.gd: the shape's vertices and normals for one frame."""
    curves, change = curves_of(shape, frame)
    n = len(shape["arc"])
    tissue = ts.Tissue(np.array(shape["curve"]), np.array(shape["arc"]), np.array(shape["gain"]),
                       np.array(shape["weight"]), np.array(shape["offset"]).reshape(n, 3),
                       np.array(shape["centre"]).reshape(n, 2), np.array(shape["normal"]).reshape(n, 3))
    return ts.place(tissue, curves, change, np.array(shape["belly_length"]))


def stretch_check(asset: dict[str, Any]) -> dict[str, Any]:
    """Largest edge-length ratio per triangle against the neutral pose (1 = undistorted), per muscle and pose."""
    session = BioHandSession()
    session.reset()
    neutral = session.frame(include_bodies=True, include_paths=True)
    frames = {}
    for name, angles in STRETCH_POSES.items():
        session.reset({k: float(np.radians(v)) for k, v in angles.items()})
        frames[name] = session.frame(include_bodies=True, include_paths=True)
    out: dict[str, Any] = {}
    for sh in asset["muscles"]:
        f = np.array(sh["faces"]).reshape(-1, 3)

        def edges(v: np.ndarray, f: np.ndarray = f) -> np.ndarray:
            return np.stack([np.linalg.norm(v[f[:, i]] - v[f[:, (i + 1) % 3]], axis=1) for i in range(3)], 1)
        e0 = np.maximum(edges(rebuild(sh, neutral)[0]), 1e-6)
        out[sh["id"]] = {}
        for name, fr in frames.items():
            r = (edges(rebuild(sh, fr)[0]) / e0).max(1)
            out[sh["id"]][name] = {"p99": round(float(np.percentile(r, 99)), 2), "max": round(float(r.max()), 1)}
    return out


def add_first_metacarpal(meshes: dict[str, np.ndarray], nerves: dict[str, np.ndarray]) -> dict[str, Any]:
    """The BodyParts3D extract has no first metacarpal; Z-Anatomy (derived from the same body) has one. It is brought
    into BodyParts3D coordinates with the bones both sources contain, and used only to estimate the thumb's pose."""
    mapping = yaml.safe_load((ROOT / "data/mappings/zanatomy_nerves_to_catalog.yaml").read_text(encoding="utf-8"))
    sim = similarity_icp_pairs([(nerves[f"bone:{z}|v"].astype(float), meshes[f"bone:{b}|v"].astype(float))
                                for z, b in mapping["bones"].items()])
    meshes["bone:firstmc_r|v"] = sim.apply(nerves["bone:First metacarpal bone.r|v"].astype(float))
    return {"from": "Z-Anatomy, First metacarpal bone.r", "bones_used": len(mapping["bones"]), "rms_mm": round(sim.rms, 2)}


def load_npz(path: Path) -> tuple[dict[str, np.ndarray], dict[str, Any]]:
    with np.load(path, allow_pickle=False) as z:
        return {k: z[k] for k in z.files if k != "manifest"}, json.loads(str(z["manifest"]))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--meshes", type=Path, required=True)
    ap.add_argument("--nerves", type=Path, help="n2_nerves.npz: adds the first metacarpal, for the thumb's pose")
    args = ap.parse_args()
    meshes, manifest = load_npz(args.meshes)
    mc1 = add_first_metacarpal(meshes, load_npz(args.nerves)[0]) if args.nerves else None
    asset, report = fit(meshes)
    report["first_metacarpal"] = mc1
    report["stretch_vs_neutral"] = {"poses_deg": STRETCH_POSES, "muscles": stretch_check(asset)}
    report["source_manifest"] = {k: v for k, v in manifest.items() if k != "structures"}
    OUT_ASSET.parent.mkdir(parents=True, exist_ok=True)
    OUT_ASSET.write_text(json.dumps(asset, separators=(",", ":")) + "\n", encoding="utf-8")
    OUT_REPORT.parent.mkdir(parents=True, exist_ok=True)
    OUT_REPORT.write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8")
    print(json.dumps({k: report[k] for k in ("source_pose", "source_digits", "registration", "excluded", "mirrored")}, indent=1))
    print(len(asset["muscles"]), "muscles bound; asset", OUT_ASSET.stat().st_size // 1024, "KB (gitignored)")


if __name__ == "__main__":
    main()
