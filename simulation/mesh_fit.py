"""Fitting illustrative anatomical meshes to the model (N2 step 2). Display only: nothing here enters the physics.

Three tools:

* ``similarity_icp``: rotation, translation and uniform scale that bring one point cloud onto another (used to
  place the BodyParts3D bones on the model's bones). Several starts from the principal axes; trimmed ICP.
* ``path_frames`` / ``bind`` / ``reconstruct``: a mesh is bound to muscle paths. Each vertex keeps the path it is
  nearest to, its arc-length fraction ``s`` along that path, and its offset in a frame that moves with the path.
  Rebuilt from a new path, the mesh bends with it. Rebuilt from the binding path, it is unchanged (tested).
  ``godot_app/scripts/shape_skin.gd`` implements the same frame rule; ``tests/test_n2_mesh_fit.py`` compares them.

The frame rule (must stay identical in both languages): tangent at point i = normalize(P[i+1] - P[i-1]) with
one-sided ends; first normal = normalize(t0 × ref); later normals are the previous normal projected off the new
tangent (parallel transport); binormal = t × n. ``ref`` is a direction fixed in the body where the path starts,
so that the frame turns with that body (e.g. with forearm rotation). Without one, ref = +Y unless |t0·Y| ≥ 0.9,
then +X (world-fixed: only for tests and paths whose start never rotates).

Twist (optional ``ref_end``, a direction fixed in the body where the path ends): a path's geometry does not show
rotation about its own axis, so parallel transport alone leaves the distal end behind when, for example, the hand
pronates. With ``ref_end``, the end normal should be normalize(t_end × ref_end); the angle phi about t_end from the
transported end normal to it is spread linearly with arc length: normal i turns by phi·cum_i/cum_end about t_i
(n_i ← n_i cos + (t_i × n_i) sin), and the binormal is recomputed. phi = atan2((n × n_e)·t, n·n_e), so it is
ambiguous only at 180 degrees; ``scripts/n2_fit_meshes.py`` chooses ref_end so that phi = 0 in the binding pose.
"""


from __future__ import annotations

import itertools
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

UP = np.array([0.0, 1.0, 0.0])
RIGHT = np.array([1.0, 0.0, 0.0])


# ---------------- registration ----------------
@dataclass(frozen=True)
class Similarity:
    scale: float
    rotation: np.ndarray       # 3x3
    translation: np.ndarray    # 3
    rms: float                 # trimmed RMS distance after fitting (target units)

    def apply(self, pts: np.ndarray) -> np.ndarray:
        return self.scale * pts @ self.rotation.T + self.translation


def _umeyama(src: np.ndarray, dst: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
    mu_s, mu_d = src.mean(0), dst.mean(0)
    a, b = src - mu_s, dst - mu_d
    u, sig, vt = np.linalg.svd(b.T @ a / len(src))
    d = np.eye(3)
    d[2, 2] = np.sign(np.linalg.det(u @ vt))
    r = u @ d @ vt
    s = float(np.trace(np.diag(sig) @ d) / (a**2).sum(1).mean())
    return s, r, mu_d - s * r @ mu_s


def similarity_icp(src: np.ndarray, dst: np.ndarray, iters: int = 60, trim: float = 0.9) -> Similarity:
    """Best similarity transform of ``src`` onto ``dst`` over 4 principal-axis starts (proper rotations only)."""
    tree = cKDTree(dst)

    def axes(p: np.ndarray) -> np.ndarray:
        _, _, vt = np.linalg.svd(p - p.mean(0), full_matrices=False)
        return vt

    a_s, a_d = axes(src), axes(dst)
    scale0 = np.sqrt(((dst - dst.mean(0)) ** 2).sum(1).mean() / ((src - src.mean(0)) ** 2).sum(1).mean())
    best: Similarity | None = None
    for signs in itertools.product((1.0, -1.0), repeat=2):
        flip = np.diag([signs[0], signs[1], signs[0] * signs[1]])
        r = a_d.T @ flip @ a_s
        s, t = scale0, dst.mean(0) - scale0 * r @ src.mean(0)
        for _ in range(iters):
            moved = s * src @ r.T + t
            dist, idx = tree.query(moved)
            keep = dist <= np.quantile(dist, trim)
            s, r, t = _umeyama(src[keep], dst[idx[keep]])
        dist, _ = tree.query(s * src @ r.T + t)
        kept = np.sort(dist)[: max(1, int(trim * len(dist)))]
        rms = float(np.sqrt((kept**2).mean()))
        if best is None or rms < best.rms:
            best = Similarity(float(s), r, t, rms)
    assert best is not None
    return best


def similarity_icp_pairs(pairs: list[tuple[np.ndarray, np.ndarray]], iters: int = 60, trim: float = 0.9) -> Similarity:
    """One similarity transform for several corresponding parts (e.g. bone k of the source onto bone k of the
    target): closest points are searched only within the matching part. Starts as ``similarity_icp`` does."""
    trees = [cKDTree(d) for _, d in pairs]
    src_all = np.vstack([s_ for s_, _ in pairs])
    dst_all = np.vstack([d for _, d in pairs])
    seed = similarity_icp(src_all, dst_all, iters=5, trim=trim)          # start: unpaired, from principal axes
    s, r, t = seed.scale, seed.rotation, seed.translation
    for _ in range(iters):
        a, b = [], []
        for (src, dst), tree in zip(pairs, trees, strict=True):
            dist, idx = tree.query(s * src @ r.T + t)
            keep = dist <= np.quantile(dist, trim)
            a.append(src[keep])
            b.append(dst[idx[keep]])
        s, r, t = _umeyama(np.vstack(a), np.vstack(b))
    d_all = np.concatenate([tree.query(s * src @ r.T + t)[0] for (src, _), tree in zip(pairs, trees, strict=True)])
    kept = np.sort(d_all)[: max(1, int(trim * len(d_all)))]
    return Similarity(float(s), r, t, float(np.sqrt((kept**2).mean())))


def vertex_normals(vertices: np.ndarray, faces: np.ndarray) -> np.ndarray:
    """Area-weighted vertex normals (zero-area vertices get +Y)."""
    n = np.zeros_like(vertices)
    fn = np.cross(vertices[faces[:, 1]] - vertices[faces[:, 0]], vertices[faces[:, 2]] - vertices[faces[:, 0]])
    for k in range(3):
        np.add.at(n, faces[:, k], fn)
    norm = np.linalg.norm(n, axis=1, keepdims=True)
    return np.where(norm > 1e-15, n / np.maximum(norm, 1e-15), UP)


# ---------------- path frames, binding, reconstruction ----------------
def dedupe(points: np.ndarray, tol: float = 1e-9) -> np.ndarray:
    out = [points[0]]
    for p in points[1:]:
        if np.linalg.norm(p - out[-1]) > tol:
            out.append(p)
    return np.array(out)


def default_ref(t0: np.ndarray) -> np.ndarray:
    return UP if abs(t0 @ UP) < 0.9 else RIGHT


def path_frames(points: np.ndarray, ref: np.ndarray | None = None, ref_end: np.ndarray | None = None
                ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """(points, cumulative arc length, tangents, normals, binormals) under the frame rule in the module docstring."""
    p = dedupe(np.asarray(points, dtype=float))
    m = len(p) - 1
    if m < 1:
        raise ValueError("a path needs two distinct points")
    seg = np.linalg.norm(np.diff(p, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    t = np.array([p[min(i + 1, m)] - p[max(i - 1, 0)] for i in range(m + 1)])
    t /= np.linalg.norm(t, axis=1, keepdims=True)
    n = np.zeros_like(t)
    r = default_ref(t[0]) if ref is None else np.asarray(ref, dtype=float)
    n[0] = np.cross(t[0], r)
    if np.linalg.norm(n[0]) < 1e-9:                      # ref parallel to the first tangent
        n[0] = np.cross(t[0], default_ref(t[0]))
    n[0] /= np.linalg.norm(n[0])
    for i in range(1, m + 1):
        q = n[i - 1] - t[i] * (n[i - 1] @ t[i])
        n[i] = q / np.linalg.norm(q) if np.linalg.norm(q) > 1e-9 else n[i - 1]
    if ref_end is not None:
        ne = np.cross(t[m], np.asarray(ref_end, dtype=float))
        if np.linalg.norm(ne) > 1e-9:                    # ref_end parallel to the last tangent: no twist
            ne /= np.linalg.norm(ne)
            phi = np.arctan2(np.cross(n[m], ne) @ t[m], n[m] @ ne)
            ang = phi * cum / cum[-1]
            n = n * np.cos(ang)[:, None] + np.cross(t, n) * np.sin(ang)[:, None]
    b = np.cross(t, n)
    b /= np.linalg.norm(b, axis=1, keepdims=True)
    return p, cum, t, n, b


def _frame_at(frames: tuple, i: np.ndarray, u: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    p, _, t, n, _ = frames
    q = p[i] + u[:, None] * (p[i + 1] - p[i])
    tt = t[i] + u[:, None] * (t[i + 1] - t[i])
    tt /= np.linalg.norm(tt, axis=1, keepdims=True)
    nn = n[i] + u[:, None] * (n[i + 1] - n[i])
    nn -= tt * (nn * tt).sum(1, keepdims=True)
    nn /= np.linalg.norm(nn, axis=1, keepdims=True)
    return q, tt, nn, np.cross(tt, nn)


@dataclass
class Binding:
    path: np.ndarray       # (N,) index of the path each vertex follows
    s: np.ndarray          # (N,) arc-length fraction along that path, 0..1
    offset: np.ndarray     # (N, 3) offset along (tangent, normal, binormal)
    distance: np.ndarray   # (N,) distance to the path when bound (diagnostic)
    normal: np.ndarray | None = None   # (N, 3) vertex normal in the same local frame, if given


def bind(vertices: np.ndarray, paths: list[np.ndarray], refs: list[np.ndarray] | None = None,
         normals: np.ndarray | None = None, refs_end: list[np.ndarray] | None = None) -> Binding:
    """Bind vertices to their nearest path; ``refs[k]`` and ``refs_end[k]`` are path k's frame references at its
    start and end (see the module docstring)."""
    v = np.asarray(vertices, dtype=float)
    best_d = np.full(len(v), np.inf)
    out_path = np.zeros(len(v), dtype=int)
    out_i = np.zeros(len(v), dtype=int)
    out_u = np.zeros(len(v))
    all_frames = [path_frames(p, None if refs is None else refs[k], None if refs_end is None else refs_end[k])
                  for k, p in enumerate(paths)]
    for k, fr in enumerate(all_frames):
        p = fr[0]
        a, d = p[:-1], np.diff(p, axis=0)                       # segments
        rel = v[:, None, :] - a[None, :, :]
        u = np.clip((rel * d[None]).sum(2) / (d**2).sum(1)[None], 0.0, 1.0)
        dist = np.linalg.norm(rel - u[:, :, None] * d[None], axis=2)
        j = dist.argmin(1)
        dj = dist[np.arange(len(v)), j]
        better = dj < best_d
        best_d[better], out_path[better] = dj[better], k
        out_i[better], out_u[better] = j[better], u[np.arange(len(v)), j][better]
    s = np.zeros(len(v))
    off = np.zeros_like(v)
    nrm = None if normals is None else np.zeros_like(v)
    for k, fr in enumerate(all_frames):
        sel = out_path == k
        if not sel.any():
            continue
        p, cum = fr[0], fr[1]
        i, u = out_i[sel], out_u[sel]
        seglen = cum[i + 1] - cum[i]
        s[sel] = (cum[i] + u * seglen) / cum[-1]
        q, t, n, b = _frame_at(fr, i, u)
        r = v[sel] - q
        off[sel] = np.stack([(r * t).sum(1), (r * n).sum(1), (r * b).sum(1)], axis=1)
        if nrm is not None and normals is not None:
            w = normals[sel]
            nrm[sel] = np.stack([(w * t).sum(1), (w * n).sum(1), (w * b).sum(1)], axis=1)
    return Binding(out_path, s, off, best_d, nrm)


def reconstruct(binding: Binding, paths: list[np.ndarray], refs: list[np.ndarray] | None = None,
                with_normals: bool = False, refs_end: list[np.ndarray] | None = None
                ) -> np.ndarray | tuple[np.ndarray, np.ndarray]:
    """Vertices (and, with ``with_normals``, unit normals) rebuilt along ``paths``."""
    out = np.zeros((len(binding.s), 3))
    out_n = np.zeros((len(binding.s), 3))
    for k, pts in enumerate(paths):
        sel = binding.path == k
        if not sel.any():
            continue
        fr = path_frames(pts, None if refs is None else refs[k], None if refs_end is None else refs_end[k])
        cum = fr[1]
        target = binding.s[sel] * cum[-1]
        i = np.clip(np.searchsorted(cum, target, side="right") - 1, 0, len(cum) - 2)
        u = np.clip((target - cum[i]) / (cum[i + 1] - cum[i]), 0.0, 1.0)
        q, t, n, b = _frame_at(fr, i, u)
        o = binding.offset[sel]
        out[sel] = q + o[:, :1] * t + o[:, 1:2] * n + o[:, 2:3] * b
        if binding.normal is not None:
            w = binding.normal[sel]
            nn = w[:, :1] * t + w[:, 1:2] * n + w[:, 2:3] * b
            out_n[sel] = nn / np.maximum(np.linalg.norm(nn, axis=1, keepdims=True), 1e-15)
    return (out, out_n) if with_normals else out


# ---------------- rigid binding to bones (nerves) ----------------
Pose = tuple[np.ndarray, np.ndarray]     # (position (3,), rotation matrix (3, 3)) of a body


@dataclass
class RigidBinding:
    """Each vertex follows its nearest body a, blended with a second body b near the boundary between them.

    b is the nearest body among a's ``neighbours`` (bodies joined to a by a joint; all bodies when none are given),
    so that a vertex never blends across, for example, two fingers. With d1, d2 the distances to the bone points
    of a and b, b's weight is w = 0.5·clip(1 − (d2 − d1)/blend, 0, 1) (0.5 where the two are equally near, 0 once b
    is ``blend`` farther); ``blend`` may depend on the pair (``pair_blend``). Position (must stay identical in
    godot_app/scripts/nerve_skin.gd, which only reads w) = (1 − w)·X_a(local_a) + w·X_b(local_b).
    """
    bodies: list[str]
    a: np.ndarray          # (N,) index into bodies: nearest body
    b: np.ndarray          # (N,) second nearest body
    w: np.ndarray          # (N,) weight of b, 0..0.5
    local_a: np.ndarray    # (N, 3) position in body a's frame at binding
    local_b: np.ndarray    # (N, 3) position in body b's frame at binding
    distance: np.ndarray   # (N,) distance to the nearest bone point at binding (diagnostic)
    normal_a: np.ndarray | None = None
    normal_b: np.ndarray | None = None


def bind_rigid(vertices: np.ndarray, poses: dict[str, Pose], bone_points: dict[str, np.ndarray],
               blend: float, normals: np.ndarray | None = None,
               neighbours: dict[str, set[str]] | None = None,
               pair_blend: dict[frozenset[str], float] | None = None) -> RigidBinding:
    """Bind vertices to the bodies in ``bone_points`` (bone points in the same frame as ``poses``, at binding)."""
    v = np.asarray(vertices, dtype=float)
    bodies = sorted(bone_points)
    dist = np.column_stack([cKDTree(bone_points[name]).query(v)[0] for name in bodies])
    a = dist.argmin(1)
    b = a.copy()
    for k, name in enumerate(bodies):
        sel = a == k
        if not sel.any():
            continue
        if neighbours is None:
            cand = [j for j in range(len(bodies)) if j != k]
        else:
            cand = [bodies.index(n) for n in sorted(neighbours.get(name, set())) if n in bone_points]
        if cand:
            b[sel] = np.array(cand)[dist[np.ix_(sel, cand)].argmin(1)]
    d1, d2 = dist[np.arange(len(v)), a], dist[np.arange(len(v)), b]
    width = np.full(len(v), float(blend))
    for pair, value in (pair_blend or {}).items():
        names = sorted(pair)
        if all(n in bodies for n in names):
            i, j = bodies.index(names[0]), bodies.index(names[1])
            width[((a == i) & (b == j)) | ((a == j) & (b == i))] = value
    w = np.where(b == a, 0.0, 0.5 * np.clip(1.0 - (d2 - d1) / width, 0.0, 1.0))

    def local(idx: np.ndarray, pts: np.ndarray, rotate_only: bool) -> np.ndarray:
        out = np.zeros_like(pts)
        for k, name in enumerate(bodies):
            sel = idx == k
            if sel.any():
                pos, rot = poses[name]
                out[sel] = (pts[sel] - (0.0 if rotate_only else pos)) @ rot     # R^T (p - pos)
        return out
    na = nb = None
    if normals is not None:
        na, nb = local(a, normals, True), local(b, normals, True)
    return RigidBinding(bodies, a, b, w, local(a, v, False), local(b, v, False), d1, na, nb)


def reconstruct_rigid(binding: RigidBinding, poses: dict[str, Pose], with_normals: bool = False
                      ) -> np.ndarray | tuple[np.ndarray, np.ndarray]:
    """Vertices (and unit normals) for new body poses."""
    pos = np.array([poses[n][0] for n in binding.bodies])
    rot = np.array([poses[n][1] for n in binding.bodies])
    pa = pos[binding.a] + np.einsum("nij,nj->ni", rot[binding.a], binding.local_a)
    pb = pos[binding.b] + np.einsum("nij,nj->ni", rot[binding.b], binding.local_b)
    w = binding.w[:, None]
    out = (1 - w) * pa + w * pb
    if not with_normals:
        return out
    assert binding.normal_a is not None and binding.normal_b is not None
    n = (1 - w) * np.einsum("nij,nj->ni", rot[binding.a], binding.normal_a) \
        + w * np.einsum("nij,nj->ni", rot[binding.b], binding.normal_b)
    return out, n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-15)


# ---------------- simple mesh utilities ----------------
def read_obj(text: str) -> tuple[np.ndarray, np.ndarray]:
    """Vertices and triangle faces of a Wavefront OBJ (polygons fanned into triangles)."""
    verts, faces = [], []
    for line in text.splitlines():
        if line.startswith("v "):
            verts.append([float(x) for x in line.split()[1:4]])
        elif line.startswith("f "):
            idx = [int(tok.split("/")[0]) for tok in line.split()[1:]]
            idx = [i - 1 if i > 0 else len(verts) + i for i in idx]
            faces += [[idx[0], idx[k], idx[k + 1]] for k in range(1, len(idx) - 1)]
    return np.array(verts, dtype=float).reshape(-1, 3), np.array(faces, dtype=np.int64).reshape(-1, 3)


def decimate(vertices: np.ndarray, faces: np.ndarray, cell: float) -> tuple[np.ndarray, np.ndarray]:
    """Vertex clustering on a grid of size ``cell``: cluster means become vertices; degenerate faces are dropped."""
    key = np.floor(vertices / cell).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.ravel()
    n = inv.max() + 1
    sums = np.zeros((n, 3))
    np.add.at(sums, inv, vertices)
    counts = np.bincount(inv, minlength=n)[:, None]
    nf = inv[faces]
    ok = (nf[:, 0] != nf[:, 1]) & (nf[:, 1] != nf[:, 2]) & (nf[:, 0] != nf[:, 2])
    nf = nf[ok]
    if len(nf):
        _, first = np.unique(np.sort(nf, axis=1), axis=0, return_index=True)   # drop duplicates, keep winding
        nf = nf[np.sort(first)]
    return sums / counts, nf
