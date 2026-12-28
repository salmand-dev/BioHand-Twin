"""N2 step 2: mesh fitting tools, on SYNTHETIC shapes (no anatomical data in these tests)."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from simulation.mesh_fit import bind, decimate, path_frames, read_obj, reconstruct, similarity_icp


def _surface(n, seed):
    """SYNTHETIC bone-like surface: a bent, tapered ellipsoid (mm), sampled at n random surface points."""
    rng = np.random.default_rng(seed)
    u, v = rng.uniform(-1, 1, n), rng.uniform(0, 2 * np.pi, n)
    r = np.sqrt(1 - u**2) * (1 + 0.3 * u)
    p = np.column_stack([30 * u, 8 * r * np.cos(v), 4 * r * np.sin(v)])
    p[:, 1] += 6 * u**2                                            # bend: not symmetric
    return p


def test_similarity_icp_recovers_a_known_transform():
    src = _surface(1500, 0)                                        # one sampling of the surface
    rot = Rotation.from_euler("xyz", [40, -25, 70], degrees=True).as_matrix()
    dst = 0.001 * _surface(6000, 1) @ rot.T + np.array([0.3, -0.1, 0.05])   # another, denser one: mm -> m, moved
    fit = similarity_icp(src, dst)
    assert fit.scale == pytest.approx(0.001, rel=0.01)
    assert np.allclose(fit.rotation, rot, atol=0.02)
    assert fit.rms < 3e-4                                          # 0.3 mm at a 60 mm-long shape


def test_binding_reproduces_the_mesh_on_the_same_path_and_bends_with_it():
    path0 = np.array([[0, 0, 0], [0.05, 0, 0], [0.075, 0, 0], [0.10, 0, 0.0]])
    rng = np.random.default_rng(2)
    verts = np.column_stack([rng.uniform(0, 0.1, 300), rng.normal(0, 0.004, 300), rng.normal(0, 0.004, 300)])
    ref = np.array([0.0, 0.3, 1.0])                                 # a direction fixed in the path's start body
    b = bind(verts, [path0], [ref])
    assert np.allclose(reconstruct(b, [path0], [ref]), verts, atol=1e-12)
    # a rigid motion of path and start body moves the mesh rigidly with them (exact)
    rot = Rotation.from_euler("zyx", [30, -50, 15], degrees=True).as_matrix()
    shift = np.array([0.2, -0.3, 0.1])
    assert np.allclose(reconstruct(b, [path0 @ rot.T + shift], [rot @ ref]), verts @ rot.T + shift, atol=1e-12)
    # a world-fixed reference would not follow the rotation: the reason the reference belongs to the body
    bw = bind(verts, [path0])
    assert not np.allclose(reconstruct(bw, [path0 @ rot.T + shift]), verts @ rot.T + shift, atol=1e-6)
    # bending at the middle: on the last segment, whose two ends share one direction, distances are kept exactly
    path1 = np.array([[0, 0, 0], [0.05, 0, 0], [0.05, 0.025, 0], [0.05, 0.05, 0.0]])
    moved = reconstruct(b, [path1], [ref])
    end = b.s > 0.75                                               # vertices bound to the last segment
    d_new = np.hypot(moved[end, 0] - 0.05, moved[end, 2])           # distance to the new second segment (x=0.05, z=0)
    assert np.allclose(d_new, np.linalg.norm(b.offset[end, 1:], axis=1), atol=1e-9)


def test_twist_follows_the_end_body_and_is_spread_along_the_path():
    """SYNTHETIC straight path: turning only the end body by 60 degrees about the path turns the distal vertices by 60
    degrees and the proximal ones by nothing, linearly in between; rigid motions still move the mesh rigidly."""
    path = np.array([[0, 0, 0], [0.05, 0, 0], [0.10, 0, 0.0]])
    rng = np.random.default_rng(7)
    verts = np.column_stack([rng.uniform(0, 0.1, 200), rng.normal(0, 0.004, 200), rng.normal(0, 0.004, 200)])
    ref, ref_end = np.array([0.0, 1.0, 0.0]), np.array([0.0, 1.0, 0.0])    # zero twist: t x ref = t x ref_end = +Z
    _, _, _, n, _ = path_frames(path, ref, ref_end)
    assert np.allclose(n, [0, 0, 1], atol=1e-12)
    b = bind(verts, [path], [ref], refs_end=[ref_end])
    assert np.allclose(reconstruct(b, [path], [ref], refs_end=[ref_end]), verts, atol=1e-12)
    turn = Rotation.from_euler("x", 60, degrees=True)
    moved = reconstruct(b, [path], [ref], refs_end=[turn.apply(ref_end)])
    y0, z0, y1, z1 = verts[:, 1], verts[:, 2], moved[:, 1], moved[:, 2]
    ang = np.degrees(np.arctan2(y0 * z1 - z0 * y1, y0 * y1 + z0 * z1))    # turn about +x, vertex by vertex
    assert np.allclose(moved[:, 0], verts[:, 0], atol=1e-12)
    # exact at the path points; between them the normal is interpolated linearly and renormalised (< 0.2 deg here)
    assert np.allclose(ang, 60 * b.s, atol=0.2)                           # s = x / 0.1 on this path
    rot = Rotation.from_euler("zyx", [30, -50, 15], degrees=True)
    shift = np.array([0.2, -0.3, 0.1])
    rigid = reconstruct(b, [rot.apply(path) + shift], [rot.apply(ref)], refs_end=[rot.apply(ref_end)])
    assert np.allclose(rigid, rot.apply(verts) + shift, atol=1e-12)


def test_vertices_follow_their_nearest_path():
    pa = np.array([[0, 0, 0], [0.1, 0, 0.0]])
    pb = np.array([[0, 0.02, 0], [0.1, 0.02, 0.0]])
    verts = np.array([[0.05, 0.002, 0], [0.05, 0.018, 0], [0.02, -0.003, 0]])
    b = bind(verts, [pa, pb])
    assert b.path.tolist() == [0, 1, 0]
    assert np.allclose(reconstruct(b, [pa, pb]), verts, atol=1e-12)


def test_frames_are_orthonormal_and_do_not_need_unique_points():
    p, cum, t, n, b = path_frames(np.array([[0, 0, 0], [0, 0, 0], [0.01, 0.0, 0], [0.02, 0.01, 0.005]]))
    assert len(p) == 3 and cum[-1] > 0
    for k in range(3):
        m = np.stack([t[k], n[k], b[k]])
        assert np.allclose(m @ m.T, np.eye(3), atol=1e-12)


def test_obj_reading_and_decimation():
    obj = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n"
    v, f = read_obj(obj)
    assert v.shape == (4, 3) and f.tolist() == [[0, 1, 2], [0, 2, 3]]
    rng = np.random.default_rng(3)
    big = rng.uniform(0, 1, (2000, 3))
    faces = rng.integers(0, 2000, (3000, 3))
    dv, df = decimate(big, faces, 0.25)
    assert len(dv) <= 64 and df.max() < len(dv)
    assert not np.any((df[:, 0] == df[:, 1]) | (df[:, 1] == df[:, 2]) | (df[:, 0] == df[:, 2]))


def test_paired_registration_and_rotating_normals():
    from simulation.mesh_fit import similarity_icp_pairs, vertex_normals
    a, b = _surface(1200, 0), _surface(1200, 4) * 0.6 + np.array([0, 40, 0])   # two SYNTHETIC "bones"
    rot = Rotation.from_euler("xyz", [10, 60, -30], degrees=True).as_matrix()
    move = np.array([0.1, 0.2, -0.05])
    dst_a = 0.001 * _surface(5000, 5) @ rot.T + move
    dst_b = 0.001 * (_surface(5000, 6) * 0.6 + np.array([0, 40, 0])) @ rot.T + move
    fit = similarity_icp_pairs([(a, dst_a), (b, dst_b)])
    assert fit.scale == pytest.approx(0.001, rel=0.01) and np.allclose(fit.rotation, rot, atol=0.02)
    # normals bound to a path rotate with it
    v = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]) * 0.01 + np.array([0.05, 0, 0])
    f = np.array([[0, 1, 2], [0, 2, 3], [0, 3, 1], [1, 3, 2]])
    nrm = vertex_normals(v, f)
    path = np.array([[0, 0, 0], [0.1, 0, 0.0]])
    ref = np.array([0.0, 0.0, 1.0])
    bd = bind(v, [path], [ref], normals=nrm)
    r2 = Rotation.from_euler("z", 90, degrees=True).as_matrix()
    _, n2 = reconstruct(bd, [path @ r2.T], [r2 @ ref], with_normals=True)
    assert np.allclose(n2, nrm @ r2.T, atol=1e-12)


def test_extraction_reads_elements_from_a_synthetic_archive(tmp_path):
    """SYNTHETIC archive in the BodyParts3D layout: concept -> element files FJ*.obj."""
    import importlib.util
    import json
    import sys
    import zipfile
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    sys.path.insert(0, str(root / "scripts"))
    spec = importlib.util.spec_from_file_location("n2x", root / "scripts" / "n2_extract_meshes.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    def cube(x0):
        v = "".join(f"v {x} {y} {z}\n" for x in (x0, x0 + 10) for y in (0, 10) for z in (0, 10))
        return v + "f 1 2 4 3\nf 5 6 8 7\nf 1 2 6 5\nf 3 4 8 7\nf 1 3 7 5\nf 2 4 8 6\n"
    with zipfile.ZipFile(tmp_path / "bp.zip", "w") as z:
        z.writestr("BP3D_4.0_obj_99/FJ1.obj", cube(0))
        z.writestr("BP3D_4.0_obj_99/FJ2.obj", cube(30))                 # a separate second element
    (tmp_path / "el.txt").write_text("concept id\tname\telement file id\nFMA38479\tright fdp\tFJ1\n"
                                     "FMA38479\tright fdp\tFJ2\nFMA23464\tright radius\tFJ1\n", encoding="utf-8")
    arrays, manifest = mod.extract(tmp_path / "bp.zip", tmp_path / "el.txt", cell_mm=1.0)
    s = manifest["structures"]
    assert s["muscle:flexor_digitorum_profundus"]["element_files"] == ["FJ1", "FJ2"]
    assert s["muscle:flexor_digitorum_profundus"]["vertices"] == 16 and s["bone:radius_r"]["vertices"] == 8
    assert arrays["bone:radius_r|f"].max() < 8
    missing = {m["structure"] for m in manifest["missing"]}
    assert "muscle:flexor_pollicis_longus" in missing and "CC BY 4.0" in manifest["licence"]
    json.dumps(manifest)


def test_rigid_binding_follows_bones_and_blends_between_them():
    """SYNTHETIC two-bone 'joint': a vertex near one bone moves with it; one midway gets half of each; moving both
    bones by one rigid motion moves everything rigidly (exact)."""
    from simulation.mesh_fit import bind_rigid, reconstruct_rigid
    bone_a = np.column_stack([np.linspace(-0.05, -0.005, 20), np.zeros(20), np.zeros(20)])
    bone_b = np.column_stack([np.linspace(0.005, 0.05, 20), np.zeros(20), np.zeros(20)])
    eye = np.eye(3)
    poses = {"a": (np.zeros(3), eye), "b": (np.zeros(3), eye)}
    verts = np.array([[-0.03, 0.003, 0], [0.0, 0.003, 0], [0.03, 0.003, 0]])
    nrm = np.array([[0, 1.0, 0]] * 3)
    rb = bind_rigid(verts, poses, {"a": bone_a, "b": bone_b}, blend=0.01, normals=nrm)
    assert rb.bodies[rb.a[0]] == "a" and rb.bodies[rb.a[2]] == "b"     # the middle vertex is a tie
    assert rb.w[0] == 0 and rb.w[2] == 0 and rb.w[1] == pytest.approx(0.5)
    assert np.allclose(reconstruct_rigid(rb, poses), verts, atol=1e-15)
    # bend: bone b turns 90 degrees about z at the origin; the far vertex turns with it, the near one stays
    turn = Rotation.from_euler("z", 90, degrees=True).as_matrix()
    bent = reconstruct_rigid(rb, {"a": (np.zeros(3), eye), "b": (np.zeros(3), turn)})
    assert np.allclose(bent[0], verts[0]) and np.allclose(bent[2], turn @ verts[2])
    assert np.allclose(bent[1], 0.5 * verts[1] + 0.5 * turn @ verts[1])
    # rigid motion of both bones
    rot = Rotation.from_euler("zyx", [30, -50, 15], degrees=True).as_matrix()
    shift = np.array([0.2, -0.3, 0.1])
    moved, n2 = reconstruct_rigid(rb, {k: (shift, rot) for k in "ab"}, with_normals=True)
    assert np.allclose(moved, verts @ rot.T + shift, atol=1e-12) and np.allclose(n2, nrm @ rot.T, atol=1e-12)
