"""N2 step 2 (local): place the Z-Anatomy forearm and hand nerves on the model and bind them to its bones.

Input: the ``n2_nerves.npz`` returned by notebooks/N2_anatomical_meshes_colab.ipynb (meshes are never committed) and
data/mappings/zanatomy_nerves_to_catalog.yaml (which objects, which catalog nerve).
Output:
* godot_app/local_assets/anatomy_nerves.json (gitignored): bound nerve meshes for the viewer.
* reports/N2/nerve_fit_report.json: numbers only (registration, vertices kept, distances to bone); no geometry.

Fixed before the first run:
* Registration as for the muscles (scripts/n2_fit_meshes.py): source pose estimated from the Z-Anatomy bones, then
  one similarity transform for the forearm and one for the hand block. A vertex is moved by a blend of the two,
  weighted by its distances to the source forearm and hand bones (equal weights where equally near; one transform
  once the other segment is SEGMENT_BLEND_M farther), so nerves stay continuous across the wrist.
* Only what lies along the modelled forearm and hand is kept: a vertex is dropped if its nearest bone is the
  humerus, scapula or clavicle, or if it is more than KEEP_WITHIN_M from every bone. Faces touching a dropped
  vertex are dropped.
* Fingers and thumb of the source: the angles estimated from the tendons by scripts/n2_fit_meshes.py (run it first;
  read from reports/N2/fit_report.json). The nerves are not used in that estimate, so their distance to the digits
  is an independent check of it (digital_nerve_check in the report: with the estimate, and at qpos0).
* After that check, the digit angles are refined for the nerves alone (``refine_digits``): the angles at which the
  phalanges lie closest to that digit's own nerves. The muscles keep the tendon estimate.
* Digits: each connected piece of a digital nerve belongs to one digit, the one it is nearest to (median distance),
  and may follow only that digit's bones and the palm. All other objects follow the forearm, the palm and the first
  metacarpal, never a phalanx.
* Binding: each vertex follows its nearest allowed bone body, blended near their boundary with the nearest body joined to
  it by a joint (its parent or a child among the bodies that have bone meshes), at the source pose
  (simulation/mesh_fit.py, bind_rigid). Blend width BONE_BLEND_M, except FOREARM_BLEND_M between radius and ulna
  (chosen by the distortion measured at full pronation and in a fist, reports/N2/nerve_fit_report.json).
* Faces are oriented so that normals point away from the nerve's centre line (checked per object, reported).

Usage: .venv/Scripts/python.exe scripts/n2_fit_nerves.py --nerves <path>/n2_nerves.npz
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

import n2_fit_meshes as fm

from simulation.api import BioHandSession
from simulation.mesh_fit import Pose, RigidBinding, bind_rigid, reconstruct_rigid, vertex_normals

MAPPING = ROOT / "data" / "mappings" / "zanatomy_nerves_to_catalog.yaml"
OUT_ASSET = ROOT / "godot_app" / "local_assets" / "anatomy_nerves.json"
OUT_REPORT = ROOT / "reports" / "N2" / "nerve_fit_report.json"
MUSCLE_REPORT = ROOT / "reports" / "N2" / "fit_report.json"
DIGIT_CHAINS = {"thumb": ("firstmc_r", "proximal_thumb_r", "distal_thumb_r"),
                **{str(d): (f"{d}proxph_r", f"midph{d}_r", f"distph{d}_r") for d in (2, 3, 4, 5)}}
PHALANGES = frozenset(b for chain in DIGIT_CHAINS.values() for b in chain) - {"firstmc_r"}
NOT_SHOWN_BODIES = ("humerus_r", "scapula_r", "clavicle_r")
SEGMENT_BLEND_M = 0.015
KEEP_WITHIN_M = 0.04
BONE_BLEND_M = 0.01
FOREARM_BLEND_M = 0.04          # radius-ulna: wider, so pronation twists the forearm nerves smoothly
ATTRIBUTION = ("Z-Anatomy - The libre 3D atlas of anatomy - CC-BY-SA 4.0 (models derived from BodyParts3D, "
               "(c) The Database Center for Life Science)")


def _outward(v: np.ndarray, f: np.ndarray) -> float:
    """Share of vertices whose normal points away from the centroid of their 12 nearest neighbours (a thin tube:
    roughly the local centre line)."""
    n = vertex_normals(v, f)
    k = min(12, len(v))
    _, idx = cKDTree(v).query(v, k=k)
    centre = v[idx].mean(1)
    return float(((v - centre) * n).sum(1).__gt__(0).mean())


def joint_neighbours(session: BioHandSession, bodies: set[str]) -> dict[str, set[str]]:
    """Parent and children of each body in the model tree, skipping bodies without bone meshes."""
    m = session.model
    out: dict[str, set[str]] = {b: set() for b in bodies}
    for k in range(1, m.nbody):
        name = m.body(k).name
        if name not in bodies:
            continue
        p = int(m.body_parentid[k])
        while p > 0 and m.body(p).name not in bodies:
            p = int(m.body_parentid[p])
        if p > 0:
            out[name].add(m.body(p).name)
            out[m.body(p).name].add(name)
    return out


def pieces(n: int, f: np.ndarray) -> np.ndarray:
    """Connected-piece label of each vertex."""
    g = coo_matrix((np.ones(3 * len(f)), (f.ravel(), f[:, [1, 2, 0]].ravel())), shape=(n, n))
    return np.asarray(connected_components(g, directed=False)[1])


def reaches_a_digit(name: str) -> bool:
    low = name.lower()
    return "digital" in low and not low.startswith("common")


def bind_pieces(v: np.ndarray, f: np.ndarray, name: str, poses: dict[str, Pose], bones: dict[str, np.ndarray],
                neighbours: dict[str, set[str]]) -> tuple[RigidBinding, dict[str, int]]:
    """``bind_rigid`` with the bodies each piece may follow (see the module docstring); body indices refer to
    ``sorted(bones)``. Also returns the number of pieces per digit."""
    names = sorted(bones)
    label = pieces(len(v), f) if reaches_a_digit(name) else np.zeros(len(v), dtype=int)
    nrm = vertex_normals(v, f)
    trees = {d: cKDTree(np.vstack([bones[b] for b in chain if b in bones])) for d, chain in DIGIT_CHAINS.items()}
    n = len(v)
    out = RigidBinding(names, np.zeros(n, int), np.zeros(n, int), np.zeros(n), np.zeros((n, 3)), np.zeros((n, 3)),
                       np.zeros(n), np.zeros((n, 3)), np.zeros((n, 3)))
    digits: dict[str, int] = {}
    for k in np.unique(label):
        sel = label == k
        allowed = {b: p for b, p in bones.items() if b not in PHALANGES}
        if reaches_a_digit(name):
            digit = min(trees, key=lambda d: float(np.median(trees[d].query(v[sel])[0])))
            digits[digit] = digits.get(digit, 0) + 1
            allowed |= {b: bones[b] for b in DIGIT_CHAINS[digit] if b in bones}
        rb = bind_rigid(v[sel], poses, allowed, BONE_BLEND_M, normals=nrm[sel], neighbours=neighbours,
                        pair_blend={frozenset(("radius_r", "ulna_r")): FOREARM_BLEND_M})
        index = np.array([names.index(b) for b in rb.bodies])
        out.a[sel], out.b[sel], out.w[sel] = index[rb.a], index[rb.b], rb.w
        out.local_a[sel], out.local_b[sel], out.distance[sel] = rb.local_a, rb.local_b, rb.distance
        assert out.normal_a is not None and out.normal_b is not None
        out.normal_a[sel], out.normal_b[sel] = rb.normal_a, rb.normal_b
    return out, digits


def fit(nerves: dict[str, np.ndarray], mapping: dict[str, Any], digits: dict[str, float]
        ) -> tuple[dict[str, Any], dict[str, Any]]:
    """Fit and bind; ``digits`` are the source's finger and thumb angles (rad)."""
    report: dict[str, Any] = {"description": __doc__.split("\n")[0], "registration": {}, "objects": {},
                              "missing": [], "constants_m": {"segment_blend": SEGMENT_BLEND_M,
                                                             "keep_within": KEEP_WITHIN_M,
                                                             "bone_blend": BONE_BLEND_M,
                                                             "radius_ulna_blend": FOREARM_BLEND_M}}
    bones_src = {f"bone:{body}|v": nerves[f"bone:{name}|v"].astype(float)
                 for name, body in mapping["bones"].items() if f"bone:{name}|v" in nerves}
    report["missing"] += [name for name in mapping["bones"] if f"bone:{name}|v" not in nerves]
    session = BioHandSession()
    wrist, report["source_pose"] = fm.estimate_pose(session, bones_src)
    report["source_pose"]["digits_deg"] = {k: round(float(np.degrees(a)), 1) for k, a in digits.items()}
    session.reset(wrist)
    hand = fm._segment_fit(session, bones_src, fm.HAND)
    report["digital_nerve_check"] = {
        "digits_at_qpos0": digital_distance(session, nerves, mapping, hand, {**wrist, **dict.fromkeys(digits, 0.0)}),
        "digits_from_tendons": digital_distance(session, nerves, mapping, hand, {**wrist, **digits})}
    digits = refine_digits(session, nerves, mapping, hand, wrist, digits)
    report["digital_nerve_check"]["digits_refined_on_nerves"] = digital_distance(session, nerves, mapping, hand,
                                                                                 {**wrist, **digits})
    report["source_pose"]["digits_refined_deg"] = {k: round(float(np.degrees(a)), 1) for k, a in digits.items()}
    pose = {**wrist, **digits}
    fm.set_source_pose(session, pose)
    frame = session.frame(include_bodies=True, include_paths=False)
    seg = {"forearm": fm._segment_fit(session, bones_src, fm.FOREARM),
           "hand": fm._segment_fit(session, bones_src, fm.HAND)}
    for name, sim in seg.items():
        report["registration"][name] = {"scale": sim.scale, "rms_mm": 1000 * sim.rms}
    tree_f = cKDTree(np.vstack([bones_src[f"bone:{b}|v"] for b in fm.FOREARM if f"bone:{b}|v" in bones_src]))
    tree_h = cKDTree(np.vstack([bones_src[f"bone:{b}|v"] for b in fm.HAND if f"bone:{b}|v" in bones_src]))
    model = fm.model_bones(session)
    kept_bodies = {k: v for k, v in model.items() if k not in NOT_SHOWN_BODIES}
    all_names = sorted(model)
    all_trees = [cKDTree(model[k]) for k in all_names]
    poses: dict[str, Pose] = {}
    for body in kept_bodies:
        b = frame["bodies_godot"][body]
        poses[body] = (np.array(b["pos"], dtype=float), Rotation.from_quat(b["quat_xyzw"]).as_matrix())
    neighbours = joint_neighbours(session, set(kept_bodies))
    objects = []
    for name, info in mapping["objects"].items():
        key = f"nerve:{name}"
        if f"{key}|v" not in nerves:
            report["missing"].append(name)
            continue
        src = nerves[f"{key}|v"].astype(float)
        faces = nerves[f"{key}|f"].astype(np.int64)
        scale = seg["forearm"].scale
        w_h = np.clip(0.5 + scale * (tree_f.query(src)[0] - tree_h.query(src)[0]) / (2 * SEGMENT_BLEND_M), 0, 1)
        v = (1 - w_h)[:, None] * seg["forearm"].apply(src) + w_h[:, None] * seg["hand"].apply(src)
        dist = np.column_stack([t.query(v)[0] for t in all_trees])
        nearest = np.array(all_names)[dist.argmin(1)]
        keep = ~np.isin(nearest, NOT_SHOWN_BODIES) & (dist.min(1) <= KEEP_WITHIN_M)
        new_index = np.cumsum(keep) - 1
        f = faces[keep[faces].all(1)]
        f = new_index[f]
        v = v[keep]
        entry: dict[str, Any] = {"vertices_source": len(src), "vertices_kept": int(keep.sum()), "faces_kept": len(f)}
        if len(f) == 0:
            report["objects"][name] = entry
            continue
        out = _outward(v, f)
        if out < 0.5:
            f = f[:, [0, 2, 1]]
        entry["normals_outward_share"] = round(max(out, 1 - out), 3)
        entry["faces_flipped"] = bool(out < 0.5)
        rb, in_digits = bind_pieces(v, f, name, poses, kept_bodies, neighbours)
        if in_digits:
            entry["pieces_per_digit"] = in_digits
        entry["distance_to_bone_mm"] = {"median": round(1000 * float(np.median(rb.distance)), 1),
                                        "p95": round(1000 * float(np.percentile(rb.distance, 95)), 1)}
        entry["bodies"] = sorted({rb.bodies[i] for i in rb.a})
        report["objects"][name] = entry
        objects.append({"name": name, "nerve": info["nerve"], "branch": info["branch"], "faces": f.ravel().tolist(),
                        "a": rb.a.tolist(), "b": rb.b.tolist(), "w": np.round(rb.w, 4).tolist(),
                        "local_a": np.round(rb.local_a, 6).ravel().tolist(),
                        "local_b": np.round(rb.local_b, 6).ravel().tolist(),
                        "normal_a": np.round(rb.normal_a, 4).ravel().tolist() if rb.normal_a is not None else [],
                        "normal_b": np.round(rb.normal_b, 4).ravel().tolist() if rb.normal_b is not None else []})
    bodies = sorted(kept_bodies)
    asset = {"attribution": ATTRIBUTION, "licence": "CC BY-SA 4.0", "status": "illustrative shape, not computed",
             "binding_rule": "simulation/mesh_fit.py (bind_rigid)", "units": "m (Godot axes)",
             "fitted_at_pose_deg": report["source_pose"]["angles_deg"], "bodies": bodies, "objects": objects}
    return asset, report


def digital_distance(session: BioHandSession, nerves: dict[str, np.ndarray], mapping: dict[str, Any],
                     hand: Any, pose: dict[str, float]) -> dict[str, Any]:
    """Distance (mm) from each piece of the digital nerves to its nearest digit, with the digits at ``pose``."""
    fm.set_source_pose(session, pose)
    bones = fm.model_bones(session)
    trees = {d: cKDTree(np.vstack([bones[b] for b in chain])) for d, chain in DIGIT_CHAINS.items()}
    out: dict[str, Any] = {}
    medians: list[float] = []
    for name in mapping["objects"]:
        if not reaches_a_digit(name) or f"nerve:{name}|v" not in nerves:
            continue
        v = hand.apply(nerves[f"nerve:{name}|v"].astype(float))
        label = pieces(len(v), nerves[f"nerve:{name}|f"].astype(np.int64))
        out[name] = []
        for k in np.unique(label):
            d = {key: 1000 * float(np.median(t.query(v[label == k])[0])) for key, t in trees.items()}
            digit = min(d, key=d.__getitem__)
            out[name].append([digit, round(d[digit], 1)])
            medians.append(d[digit])
    return {"median_of_pieces_mm": round(float(np.median(medians)), 1) if medians else None, "pieces": out}


def refine_digits(session: BioHandSession, nerves: dict[str, np.ndarray], mapping: dict[str, Any], hand: Any,
                  wrist: dict[str, float], digits: dict[str, float]) -> dict[str, float]:
    """Digit angles (rad) that bring each digit's phalanges closest to its own digital nerves, starting from
    ``digits``: mean distance of the nerve vertices beyond the metacarpal head (best 95 %). Bounds as in
    scripts/n2_fit_meshes.py (``source_range``); the DIP stays tied to the PIP."""
    m, d = session.model, session.data
    fm.set_source_pose(session, {**wrist, **digits})
    bones = fm.model_bones(session)
    local = {}
    for chain in DIGIT_CHAINS.values():
        for body in chain:
            b = m.body(body).id
            local[body] = (b, ((bones[body] - d.xpos[b] @ fm.MJ_TO_GODOT.T)
                               @ fm._godot_rotation(d.xmat[b].reshape(3, 3)))[::3])
    trees = {k: cKDTree(np.vstack([bones[b] for b in chain])) for k, chain in DIGIT_CHAINS.items()}
    points: dict[str, list[np.ndarray]] = {k: [] for k in DIGIT_CHAINS}
    for name in mapping["objects"]:
        if not reaches_a_digit(name) or f"nerve:{name}|v" not in nerves:
            continue
        v = hand.apply(nerves[f"nerve:{name}|v"].astype(float))
        label = pieces(len(v), nerves[f"nerve:{name}|f"].astype(np.int64))
        for k in np.unique(label):
            digit = min(trees, key=lambda q: float(np.median(trees[q].query(v[label == k])[0])))
            points[digit].append(v[label == k][::4])
    centre = bones["capitate_r"].mean(0)
    out = dict(digits)
    for digit, chain in DIGIT_CHAINS.items():
        if not points[digit]:
            continue
        base = d.xpos[m.body(chain[1] if digit == "thumb" else chain[0]).id] @ fm.MJ_TO_GODOT.T     # the MCP joint
        way = (base - centre) / np.linalg.norm(base - centre)
        pts = np.vstack(points[digit])
        pts = pts[(pts - base) @ way > 0.0]
        joints = fm.THUMB_JOINTS[2:] if digit == "thumb" else fm.DIGIT_JOINTS[digit]
        rng = [fm.source_range(m, j) for j in joints]
        moving = chain[1:] if digit == "thumb" else chain

        def pose_of(x: np.ndarray, joints: tuple[str, ...] = joints, rng: list[np.ndarray] = rng) -> dict[str, float]:
            q = {j: float(np.clip(a, *r)) for j, a, r in zip(joints, x, rng, strict=True)}
            for j in joints:
                if j.startswith("pm"):
                    q[f"md{j[2]}_flexion_r"] = fm.DIP_PER_PIP * q[j]
            return q

        def cost(x: np.ndarray, pts: np.ndarray = pts, moving: tuple[str, ...] = moving,
                 joints: tuple[str, ...] = joints, rng: list[np.ndarray] = rng) -> float:
            for j, a in pose_of(x, joints, rng).items():
                d.qpos[m.jnt_qposadr[m.joint(j).id]] = a
            fm.mujoco.mj_kinematics(m, d)
            bone = np.vstack([local[b][1] @ fm._godot_rotation(d.xmat[local[b][0]].reshape(3, 3)).T
                              + d.xpos[local[b][0]] @ fm.MJ_TO_GODOT.T for b in moving])
            over = sum(abs(a - np.clip(a, *r)) for a, r in zip(x, rng, strict=True))
            return 1000 * fm._trimmed_mean(cKDTree(bone).query(pts)[0], 0.95) + 50 * float(over)
        x0 = [out[j] for j in joints]
        best = fm.minimize(cost, x0, method="Nelder-Mead", options={
            "maxiter": 200, "xatol": 0.005, "fatol": 0.005, "initial_simplex": fm._simplex(x0, 0.35)})
        out |= pose_of(best.x)
        cost(best.x)
    return out


def rebuild(obj: dict[str, Any], bodies: list[str], frame: dict[str, Any]) -> tuple[np.ndarray, np.ndarray]:
    """Python reference of godot_app/scripts/nerve_skin.gd: an object's vertices and normals for one frame."""
    poses: dict[str, Pose] = {}
    for name in bodies:
        b = frame["bodies_godot"][name]
        poses[name] = (np.array(b["pos"], dtype=float), Rotation.from_quat(b["quat_xyzw"]).as_matrix())
    n = len(obj["a"])
    rb = RigidBinding(bodies, np.array(obj["a"]), np.array(obj["b"]), np.array(obj["w"]),
                      np.array(obj["local_a"]).reshape(n, 3), np.array(obj["local_b"]).reshape(n, 3), np.zeros(n),
                      np.array(obj["normal_a"]).reshape(n, 3), np.array(obj["normal_b"]).reshape(n, 3))
    out = reconstruct_rigid(rb, poses, with_normals=True)
    assert isinstance(out, tuple)
    return out


def stretch_check(asset: dict[str, Any]) -> dict[str, Any]:
    """Largest edge-length ratio per triangle against the neutral pose, per object and pose (as for the muscles)."""
    session = BioHandSession()
    session.reset()
    neutral = session.frame(include_bodies=True, include_paths=False)
    frames = {}
    for name, angles in fm.STRETCH_POSES.items():
        session.reset({k: float(np.radians(v)) for k, v in angles.items()})
        frames[name] = session.frame(include_bodies=True, include_paths=False)
    out: dict[str, Any] = {}
    for obj in asset["objects"]:
        f = np.array(obj["faces"]).reshape(-1, 3)

        def edges(v: np.ndarray, f: np.ndarray = f) -> np.ndarray:
            return np.stack([np.linalg.norm(v[f[:, i]] - v[f[:, (i + 1) % 3]], axis=1) for i in range(3)], 1)
        e0 = np.maximum(edges(rebuild(obj, asset["bodies"], neutral)[0]), 1e-7)
        out[obj["name"]] = {}
        for name, fr in frames.items():
            r = (edges(rebuild(obj, asset["bodies"], fr)[0]) / e0).max(1)
            out[obj["name"]][name] = {"p99": round(float(np.percentile(r, 99)), 2), "max": round(float(r.max()), 1)}
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--nerves", type=Path, required=True)
    args = ap.parse_args()
    with np.load(args.nerves, allow_pickle=False) as z:
        nerves = {k: z[k] for k in z.files if k != "manifest"}
        manifest = json.loads(str(z["manifest"]))
    mapping = yaml.safe_load(MAPPING.read_text(encoding="utf-8"))
    found = json.loads(MUSCLE_REPORT.read_text(encoding="utf-8")).get("source_digits", {}).get("angles_deg")
    if not found:
        raise SystemExit("reports/N2/fit_report.json has no source_digits: run scripts/n2_fit_meshes.py first")
    asset, report = fit(nerves, mapping, {k: float(np.radians(a)) for k, a in found.items()})
    report["stretch_vs_neutral"] = {"poses_deg": fm.STRETCH_POSES, "objects": stretch_check(asset)}
    report["source_manifest"] = {"blender": manifest.get("blender"), "exported": len(manifest.get("exported", [])),
                                 "nerve_like_names": len(manifest.get("nerve_like", []))}
    OUT_ASSET.parent.mkdir(parents=True, exist_ok=True)
    OUT_ASSET.write_text(json.dumps(asset, separators=(",", ":")) + "\n", encoding="utf-8")
    OUT_REPORT.parent.mkdir(parents=True, exist_ok=True)
    OUT_REPORT.write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8")
    print(json.dumps({k: report[k] for k in ("source_pose", "registration", "missing")}, indent=1))
    for name, e in report["objects"].items():
        print(f"{name[:58]:58s} kept {e['vertices_kept']:5d}/{e['vertices_source']:5d}",
              e.get("distance_to_bone_mm"), e.get("normals_outward_share"), e.get("bodies", [])[:6])
    print(len(asset["objects"]), "objects bound; asset", OUT_ASSET.stat().st_size // 1024, "KB (gitignored)")


if __name__ == "__main__":
    main()
