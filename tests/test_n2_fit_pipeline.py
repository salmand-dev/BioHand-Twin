"""N2 step 2: the local fitting pipeline end to end, on SYNTHETIC source meshes made from the model itself.

The 'source' bones are the model's own bones moved by a known similarity (into mm and another frame), and the
'source' muscles are spindles or tubes around the model's own paths, moved the same way. The pipeline must undo the
transform and place the shapes back on their paths. No anatomical data are used.
"""

import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from test_n2_tissue_shape import spindle

from simulation import tissue_shape as ts
from simulation.myosim_source import DEFAULT_MYOSIM_DIR

ROOT = Path(__file__).resolve().parents[1]
needs_model = pytest.mark.skipif(not (DEFAULT_MYOSIM_DIR / "myo_sim").is_dir(), reason="third_party/myo_sim not cloned")
ROT = Rotation.from_euler("xyz", [20, -35, 50], degrees=True).as_matrix()


def _script(name="n2_fit_meshes"):
    sys.path.insert(0, str(ROOT / "scripts"))
    spec = importlib.util.spec_from_file_location(name, ROOT / "scripts" / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _tube(path, radius):
    fr = ts.curve_frames(np.asarray(path))
    arcs = np.linspace(0, fr[1][-1], max(4, int(fr[1][-1] / 0.002)))
    tis, f = ts.tube(arcs, np.full(len(arcs), radius), np.zeros((len(arcs), 2)), 0.0, 0, 8)
    return ts.place(tis, [fr], np.zeros(1), np.zeros(1))[0], f


def _to_source(pts, rot=ROT):
    """A known placement: source = (target - t) R / scale, in mm; the whole limb lies on one side of the plane x = 0."""
    return ((pts - np.array([0.1, -0.2, 0.05])) @ rot) / 0.001 + np.array([-800.0, 0.0, 0.0])


def _join(parts):
    base = np.cumsum([0] + [len(v) for v, _ in parts])
    return np.vstack([v for v, _ in parts]), np.vstack([f + base[i] for i, (_, f) in enumerate(parts)])


@needs_model
def test_pipeline_recovers_the_placement_and_puts_bellies_back_on_their_paths():
    from simulation.api import BioHandSession
    mod = _script()
    s = BioHandSession()
    s.reset()
    frame = s.frame(include_bodies=True, include_paths=True)
    bones = mod.model_bones(s)
    rot_h = Rotation.from_euler("xyz", [-10, 15, 80], degrees=True).as_matrix()
    meshes = {f"bone:{b}|v": _to_source(bones[b]) for b in mod.FOREARM}
    meshes |= {f"bone:{b}|v": _to_source(bones[b], rot_h) for b in mod.HAND}
    truth = {}
    for mus, act, rot, radius in (("flexor_carpi_radialis", "FCR_r", ROT, 0.008),
                                  ("abductor_digiti_minimi", "UI_UB5_r", rot_h, 0.004)):
        fr = ts.curve_frames(np.array(frame["muscle_paths_godot"][act]))
        total = fr[1][-1]
        belly = spindle(fr, 0.1 * total, 0.6 * total, radius)[:2]
        dense = spindle(fr, 0.1 * total, 0.6 * total, radius, rings=500, sides=120)[0]        # points under 0.5 mm apart
        truth[mus] = (dense, total)
        v, f = _join([belly, _tube(frame["muscle_paths_godot"][act], 0.0006 if radius < 0.005 else 0.0015)])
        meshes[f"muscle:{mus}|v"], meshes[f"muscle:{mus}|f"] = _to_source(v, rot), f
    # a muscle whose mesh lies on the other side of the body is mirrored back (as BodyParts3D's FPB) ...
    fr = ts.curve_frames(np.array(frame["muscle_paths_godot"]["APB_r"]))
    v, f, _ = spindle(fr, 0.1 * fr[1][-1], 0.6 * fr[1][-1], 0.004)
    v, f = mod.mirror_left_mesh(_to_source(v, rot_h), f)
    meshes["muscle:abductor_pollicis_brevis|v"], meshes["muscle:abductor_pollicis_brevis|f"] = v, f
    # ... and one that is near the limb on neither side is left out
    v, f = _tube(frame["muscle_paths_godot"]["FPL_r"], 0.004)
    meshes["muscle:flexor_pollicis_longus|v"], meshes["muscle:flexor_pollicis_longus|f"] = _to_source(
        v + np.array([0.5, 0, 0])), f
    asset, report = mod.fit(meshes, pose={})                # the source is posed like qpos0
    for seg in ("forearm", "hand"):
        assert report["registration"][seg]["scale"] == pytest.approx(0.001, rel=1e-3)
        assert report["registration"][seg]["rms_mm"] < 0.05
    assert asset["format"] == 2 and asset["status"] == "illustrative shape, not computed"
    assert "CC Attribution 4.0" in asset["attribution"]
    shapes = {x["id"]: x for x in asset["muscles"]}
    assert set(shapes) == {"flexor_carpi_radialis", "abductor_digiti_minimi", "abductor_pollicis_brevis"}
    for mus, (surface, total) in truth.items():
        assert report["muscles"][mus]["belly_axis_to_path_mm"]["max"] < 0.8
        sh = shapes[mus]
        v, n = mod.rebuild(sh, frame)
        belly = np.array(sh["weight"]) > 0
        assert np.median(cKDTree(surface).query(v[belly])[0]) < 0.0006, mus          # back on the source surface
        assert np.allclose(np.linalg.norm(n, axis=1), 1, atol=1e-6)
        f = np.array(sh["faces"]).reshape(-1, 3)
        assert ts.mesh_volume(v, f) > 0                                               # faces outward
        assert sh["rest_length"][0] == pytest.approx(total, abs=1e-3)
        assert len(sh["arc"]) * 3 == len(sh["offset"]) == len(sh["normal"]) and len(sh["tendon"]) == len(sh["arc"])
        end = np.array(frame["muscle_paths_godot"][sh["actuators"][0]])[-1]
        assert np.linalg.norm(v - end, axis=1).min() < 0.002                          # the tendon reaches the insertion
    assert shapes["flexor_carpi_radialis"]["ref_end_bodies"] == ["secondmc_r"]
    assert list(report["mirrored"]) == ["abductor_pollicis_brevis"]
    assert report["muscles"]["abductor_pollicis_brevis"]["belly_axis_to_path_mm"]["max"] < 0.8
    assert "outside the limb" in report["excluded"]["flexor_pollicis_longus"]


@needs_model
def test_source_pose_is_recovered():
    """SYNTHETIC source bones: the model's own bones at a known pose, moved by one similarity (into mm)."""
    from simulation.api import BioHandSession
    mod = _script()
    s = BioHandSession()
    truth = {"pro_sup_r": np.radians(-60.0), "flexion_r": np.radians(20.0), "deviation_r": np.radians(-10.0)}
    s.reset(truth)
    bones = mod.model_bones(s)
    meshes = {f"bone:{b}|v": _to_source(bones[b]) for b in mod.FOREARM + mod.HAND}
    pose, info = mod.estimate_pose(BioHandSession(), meshes)
    assert pose["pro_sup_r"] == pytest.approx(truth["pro_sup_r"])
    assert info["angles_deg"] == {"pro_sup_r": -60.0, "flexion_r": 20.0, "deviation_r": -10.0}
    assert info["residual_hand_forearm_rotation_deg"] < 0.5 and info["at_range_limit"] == []


@needs_model
def test_source_digit_angles_are_recovered_from_the_tendons():
    """SYNTHETIC source tendons: thin tubes on the model's own paths at known finger and thumb angles."""
    from simulation.api import BioHandSession
    mod = _script()
    s = BioHandSession()
    flexion = {"2": (15, 30), "3": (25, 20), "4": (35, 45), "5": (10, 40)}
    truth = {f"mcp{d}_flexion_r": a for d, (a, _) in flexion.items()}
    truth |= {f"pm{d}_flexion_r": b for d, (_, b) in flexion.items()}
    truth |= {f"md{d}_flexion_r": mod.DIP_PER_PIP * b for d, (_, b) in flexion.items()}
    truth |= {"cmc_flexion_r": 10, "cmc_abduction_r": -10, "mp_flexion_r": -10, "ip_flexion_r": -20}
    s.reset({k: float(np.radians(a)) for k, a in truth.items()})
    bones = mod.model_bones(s)
    paths = s.frame(include_bodies=False, include_paths=True)["muscle_paths_godot"]
    meshes = {f"bone:{b}|v": _to_source(bones[b]) for b in (*mod.HAND, "firstmc_r")}
    tendons = {mus: [name.format(d) for d in flexion] for mus, name in mod.FINGER_TENDONS.items()}
    tendons |= {mus: [name] for mus, name in (mod.LITTLE_FINGER_TENDON | mod.THUMB_TENDONS).items()}
    for mus, acts in tendons.items():
        v, _ = _join([_tube(paths[a], 0.0005) for a in acts])
        meshes[f"muscle:{mus}|v"] = _to_source(v)
    other = BioHandSession()
    other.reset()
    found, info = mod.estimate_digits(other, {}, meshes, mod._segment_fit(other, meshes, mod.HAND))
    assert max(info["mean_distance_mm"].values()) < 1.5
    # the sum of a finger's flexions is what the tendons fix best; single joints less so
    for d, (a, b) in flexion.items():
        total = np.degrees(found[f"mcp{d}_flexion_r"] + found[f"pm{d}_flexion_r"])
        assert total == pytest.approx(a + b, abs=6), d
        assert np.degrees(found[f"mcp{d}_flexion_r"]) == pytest.approx(a, abs=8), d
        assert found[f"md{d}_flexion_r"] == pytest.approx(mod.DIP_PER_PIP * found[f"pm{d}_flexion_r"])
    assert np.degrees(found["cmc_flexion_r"]) == pytest.approx(10, abs=8)
    assert np.degrees(found["cmc_abduction_r"]) == pytest.approx(-10, abs=8)
    assert info["outside_model_range"] == []


# ---------------- GDScript against Python ----------------
def _godot(script, tmp_path, asset, frame, done):
    from test_p7_viewer import GODOT, GODOT_APP
    if not GODOT.is_file():
        pytest.skip("Godot not available")
    (tmp_path / "asset.json").write_text(json.dumps(asset), encoding="utf-8")
    (tmp_path / "frame.json").write_text(json.dumps(frame), encoding="utf-8")
    r = subprocess.run([str(GODOT), "--headless", "--path", str(GODOT_APP), "--script", f"res://tools/{script}",
                        "--", str(tmp_path / "asset.json"), str(tmp_path / "frame.json"), str(tmp_path / "out.json")],
                       capture_output=True, text=True, timeout=120, check=False)
    assert done in r.stdout, r.stdout[-2000:] + r.stderr[-2000:]
    return json.loads((tmp_path / "out.json").read_text(encoding="utf-8"))


def _unit(x):
    return (np.array(x) / np.linalg.norm(x)).tolist()


def test_godot_shape_skin_matches_the_python_reference(tmp_path):
    """godot_app/scripts/shape_skin.gd (reference build) equals simulation/tissue_shape.py on a SYNTHETIC muscle with
    two paths, a shared belly on their guide, a tendon on each path, turned bodies and a nearly doubled path point."""
    mod = _script()
    quat = {k: Rotation.from_euler("xyz", e, degrees=True).as_quat().tolist()
            for k, e in {"start_r": [40, -10, 70], "end_r": [25, 60, -20]}.items()}
    frame = {"muscle_paths_godot": {
        "A_r": [[0, 0, 0], [0.02, 0.02, 0], [0.03, 0.05, 0.01], [0.03, 0.0502, 0.0103], [0.03, 0.08, 0.02]],
        "B_r": [[0, 0.004, 0], [0.025, 0.02, 0.002], [0.04, 0.05, 0.01], [0.06, 0.07, 0.01]]},
        "bodies_godot": {k: {"pos": [0, 0, 0], "quat_xyzw": q} for k, q in quat.items()}}
    lengths = [ts.path_length(np.array(p)) for p in frame["muscle_paths_godot"].values()]
    rest = [lengths[0] + 0.006, lengths[1] + 0.010]                  # both paths are shorter now: the belly thickens
    fr = ts.curve_frames(np.array([[0.0, 0, 0], [0.03, 0.004, 0.0], [0.06, 0.0, 0.004]]))
    v, f, n = spindle(fr, 0.008, 0.045, 0.006, rings=14, sides=8)
    belly, (start, end), _ = ts.bind_belly(v + [0, 0.002, 0.001], n, fr, 2)
    parts = [(belly, f)]
    for k in (0, 1):
        arcs = np.linspace(0.04, rest[k], 9)
        parts.append(ts.tube(arcs, np.linspace(0.002, 0.001, 9), np.full((9, 2), 0.0005), 1.0, k, 6))
    tis, faces = ts.merge(parts)
    shape = {"id": "synthetic", "actuators": ["A_r", "B_r"], "guide_length": 0.055,
             "ref_bodies": ["start_r"] * 3, "ref_local": [_unit([0.2, 0.9, 0.3])] * 3,
             "ref_end_bodies": ["end_r"] * 3, "ref_end_local": [_unit([0.7, -0.1, 0.7])] * 3,
             "rest_length": rest, "belly_length": [0.0, 0.0, end - start], "faces": faces.ravel().tolist(),
             "curve": tis.curve.tolist(), "arc": tis.arc.tolist(), "gain": tis.gain.tolist(),
             "weight": tis.weight.tolist(), "offset": tis.offset.ravel().tolist(), "centre": tis.centre.ravel().tolist(),
             "normal": tis.normal.ravel().tolist(), "tendon": np.zeros(len(tis.arc)).tolist()}
    asset = {"format": 2, "attribution": "SYNTHETIC", "status": "test", "muscles": [shape]}
    v, n = mod.rebuild(shape, frame)
    got = _godot("check_shape_skin.gd", tmp_path, asset, frame, "SHAPE_CHECK_DONE")
    assert got["loaded"] and np.allclose(np.array(got["vertices"]), v, atol=2e-6)       # float32 in Godot
    assert np.allclose(np.array(got["normals"]), n, atol=2e-4)                           # (normals: 16 bit)
    # the check can see an error: without the belly's widening the two would differ far more than that
    flat = mod.rebuild({**shape, "weight": np.zeros(len(tis.arc)).tolist()}, frame)[0]
    assert np.abs(flat - v).max() > 1e-4
    old = _godot("check_shape_skin.gd", tmp_path, {**asset, "format": 1}, frame, "SHAPE_CHECK_DONE")
    assert old["loaded"] is False and old["vertices"] == []                              # an asset of the old rule


def test_godot_nerve_skin_matches_the_python_reference(tmp_path):
    """godot_app/scripts/nerve_skin.gd (reference build) equals simulation/mesh_fit.py on two SYNTHETIC nerves."""
    from simulation.mesh_fit import bind_rigid, vertex_normals
    mod = _script("n2_fit_nerves")
    path = np.array([[0.0, 0.0, 0.0], [0.03, 0.004, 0.0], [0.06, 0.0, 0.01], [0.09, -0.01, 0.01]])
    bones = {"one_r": np.array([[x, 0.012, 0.0] for x in np.linspace(0, 0.045, 40)]),
             "two_r": np.array([[x, 0.012, 0.0] for x in np.linspace(0.05, 0.09, 40)])}
    here = {b: (np.array([0.01 * i, 0.02, 0.0]), np.eye(3)) for i, b in enumerate(bones)}
    objects = []
    for name, radius in (("first", 0.002), ("second", 0.001)):
        v, f = _tube(path, radius)
        rb = bind_rigid(v, here, bones, 0.01, normals=vertex_normals(v, f), neighbours={"one_r": {"two_r"}, "two_r": {"one_r"}})
        objects.append({"name": name, "nerve": "median", "branch": None, "faces": f.ravel().tolist(), "a": rb.a.tolist(),
                        "b": rb.b.tolist(), "w": rb.w.tolist(), "local_a": rb.local_a.ravel().tolist(),
                        "local_b": rb.local_b.ravel().tolist(), "normal_a": rb.normal_a.ravel().tolist(),
                        "normal_b": rb.normal_b.ravel().tolist()})
    asset = {"attribution": "SYNTHETIC", "status": "test", "bodies": sorted(bones), "objects": objects}
    turn = {"one_r": [10, 20, 30], "two_r": [40, -10, 70]}
    frame = {"bodies_godot": {b: {"pos": [0.1 * i, 0.05, -0.02], "quat_xyzw":
                                  Rotation.from_euler("xyz", turn[b], degrees=True).as_quat().tolist()}
                              for i, b in enumerate(bones)}}
    want = [mod.rebuild(o, asset["bodies"], frame) for o in objects]
    assert any(0.1 < w < 0.9 for w in objects[0]["w"])                 # some vertices really follow both bodies
    got = _godot("check_nerve_skin.gd", tmp_path, asset, frame, "NERVE_CHECK_DONE")
    assert got["loaded"] and np.allclose(np.array(got["vertices"]), np.vstack([v for v, _ in want]), atol=2e-6)
    assert np.allclose(np.array(got["normals"]), np.vstack([n for _, n in want]), atol=2e-4)


# ---------------- nerves ----------------
def test_nerve_mapping_names_catalogued_nerves_and_model_bones():
    mapping = yaml.safe_load((ROOT / "data/mappings/zanatomy_nerves_to_catalog.yaml").read_text(encoding="utf-8"))
    catalog = yaml.safe_load((ROOT / "data/anatomy/innervation.yaml").read_text(encoding="utf-8"))
    branches = {n["id"]: {b["id"] for b in n["branches"]} for n in catalog["nerves"]}
    named_otherwise = {"Anterior interosseous nerve of forearm.r": "median", "Posterior interosseous nerve of forearm.r": "radial"}
    for name, o in mapping["objects"].items():
        assert name.endswith(".r") and o["nerve"] in branches, name
        assert o["nerve"] in name.lower() or named_otherwise[name] == o["nerve"], name
        assert o["branch"] is None or o["branch"] in branches[o["nerve"]], name
    used = [o["branch"] for o in mapping["objects"].values() if o["branch"]]
    assert len(used) == len(set(used))                                    # one object per branch
    mod = _script()
    assert set(mapping["bones"].values()) == set(mod.FOREARM + mod.HAND)


def test_digital_nerve_pieces_follow_only_their_own_digit():
    """SYNTHETIC: one object with a piece beside the index and one beside the little finger, near other digits' bones."""
    mod = _script("n2_fit_nerves")
    along = np.linspace(0, 0.09, 91)
    bones, poses = {}, {}
    for i, digit in enumerate(("2", "3", "4", "5")):
        for k, body in enumerate(mod.DIGIT_CHAINS[digit]):
            x = along[(along >= 0.03 * k) & (along <= 0.03 * (k + 1))]
            bones[body] = np.column_stack([x, np.full(len(x), 0.02 * i), np.zeros(len(x))])
    for i, body in enumerate(mod.DIGIT_CHAINS["thumb"]):
        bones[body] = np.array([[0.01 * i, -0.05, 0.0], [0.01 * i + 0.01, -0.05, 0.0]])
    bones["thirdmc_r"] = np.column_stack([np.linspace(-0.06, -0.005, 30), np.full(30, 0.02), np.zeros(30)])
    for body in bones:
        poses[body] = (np.zeros(3), np.eye(3))
    # each piece starts beside its own finger and drifts towards the next one, whose bones become the nearest
    index = _tube([[-0.02, 0.004, 0.004], [0.04, 0.006, 0.004], [0.085, 0.013, 0.004]], 0.0008)
    little = _tube([[-0.02, 0.056, 0.004], [0.04, 0.054, 0.004], [0.085, 0.047, 0.004]], 0.0008)
    v, f = _join([index, little])
    allowed = {b: set() for b in bones}
    rb, digits = mod.bind_pieces(v, f, "Proper palmar digital branches of X.r", poses, bones, allowed)
    assert digits == {"2": 1, "5": 1}
    first = np.arange(len(v)) < len(index[0])
    for sel, digit in ((first, "2"), (~first, "5")):
        followed = {rb.bodies[i] for i in np.concatenate([rb.a[sel], rb.b[sel]])}
        assert followed & mod.PHALANGES and followed <= set(mod.DIGIT_CHAINS[digit]) | {"thirdmc_r", "firstmc_r"}
    trunk, none = mod.bind_pieces(v, f, "Median nerve.r", poses, bones, allowed)
    assert none == {} and not {trunk.bodies[i] for i in trunk.a} & mod.PHALANGES
    assert mod.reaches_a_digit("Dorsal digital branches of radial nerve.r")
    assert not mod.reaches_a_digit("Common palmar digital branches of median nerve.r")


# ---------------- the locally built files and the committed reports ----------------
def test_reports_hold_numbers_only_and_name_every_exception():
    muscles = json.loads((ROOT / "reports/N2/fit_report.json").read_text(encoding="utf-8"))
    nerves = json.loads((ROOT / "reports/N2/nerve_fit_report.json").read_text(encoding="utf-8"))

    def longest(x):
        if isinstance(x, dict):
            return max([longest(v) for v in x.values()] or [0])
        if isinstance(x, list):
            return max([len(x)] + [longest(v) for v in x])
        return 0
    assert longest(muscles) < 60 and longest(nerves) < 60                 # no geometry
    assert len(muscles["muscles"]) == 26 and muscles["excluded"] == {}
    assert list(muscles["mirrored"]) == ["flexor_pollicis_brevis"]
    assert nerves["missing"] == []
    check = nerves["digital_nerve_check"]
    # the independent check: the tendon estimate brings the nerves (not used in it) closer to the digits
    assert check["digits_from_tendons"]["median_of_pieces_mm"] < 0.5 * check["digits_at_qpos0"]["median_of_pieces_mm"]


def test_local_assets_carry_their_licence_and_status():
    base = ROOT / "godot_app" / "local_assets"
    if not (base / "anatomy_shapes.json").is_file() or not (base / "anatomy_nerves.json").is_file():
        pytest.skip("N2 assets not built on this computer")
    shapes = json.loads((base / "anatomy_shapes.json").read_text(encoding="utf-8"))
    nerves = json.loads((base / "anatomy_nerves.json").read_text(encoding="utf-8"))
    assert shapes["licence"] == "CC BY 4.0" and "Database Center for Life Science" in shapes["attribution"]
    assert nerves["licence"] == "CC BY-SA 4.0" and "Z-Anatomy" in nerves["attribution"]
    for doc in (shapes, nerves):
        assert doc["status"] == "illustrative shape, not computed"
