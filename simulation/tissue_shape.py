"""Illustrative muscle bellies and tendons along the computed muscle paths (N2). Display only: nothing here enters the
physics.

What is source geometry and what is a display rule:

* Belly: the thick part of a BodyParts3D muscle mesh, resurfaced (``solid_from_mesh``, ``opening``,
  ``surface_nets``). Its size and position come from the source mesh.
* Tendon: a round tube on the path MuJoCo computes, with the cross-section area measured on the thin part of the
  source mesh. Only the area is source geometry; the round section is a display rule.
* Motion: the tendons keep their length and the belly takes up the whole change of the path length. This is the
  model's own assumption (a MuJoCo muscle has a rigid tendon). The belly keeps its volume: when its length is
  multiplied by lam, its width is multiplied by lam**-0.5 about its own axis. The model does not compute this width.

The placement rule (identical in ``godot_app/scripts/shape_skin.gd``, in GDScript and in its vertex shader;
``tests/test_n2_fit_pipeline.py`` and ``tools/check_shape_gpu.gd`` compare them):

* A curve is a path without the points closer than MIN_STEP_M to the one before (a wrapping surface can leave
  sub-millimetre segments, whose direction means nothing; the two ends always stay), with the frames of
  ``simulation.mesh_fit.path_frames`` and rounded corners. On segment i,
  at distance x from its start (length L, direction d), with c = min(CORNER_M, L/2) and
  e_i = t_i / max(t_i·d, CORNER_MIN_COS) − d:
  position q = p_i + d·x + e_i·phi(x) − e_{i+1}·phi(L − x), phi(x) = x·(1 − x/c)² for x < c, else 0;
  tangent = normalize(d + e_i·phi'(x) + e_{i+1}·phi'(L − x)). The curve passes through every path point.
* A vertex has its arc length l0 at binding, a gain g (0 before the belly, 1 after it, linear along it) and a belly
  weight w. With dL the full path's length change since binding and Lb the belly length:
  l = l0 + g·dL;  lam = clip(1 + dL/Lb, LAM_MIN, LAM_MAX);  k = 1 + w·(lam**-0.5 − 1);
  offset (n, b) = centre + (offset − centre)·k.
* A muscle with several actuators has one belly. It follows a guide: the mean of its actuators' paths, each sampled
  at GUIDE_POINTS equal arc-length steps over the same guide length; its dL is the mean of theirs.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy import ndimage

from simulation.mesh_fit import path_frames

MIN_STEP_M = 0.001
CORNER_M = 0.025
CORNER_MIN_COS = 0.35
LAM_MIN, LAM_MAX = 0.5, 1.6
GUIDE_POINTS = 20

Frames = tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]


def curve_frames(path: np.ndarray, ref: np.ndarray | None = None, ref_end: np.ndarray | None = None) -> Frames:
    """``path_frames`` of the cleaned path."""
    return path_frames(clean_path(path), ref, ref_end)


# ---------------- solid and surface from a source mesh ----------------
def _winding_along(v: np.ndarray, f: np.ndarray, shape: tuple[int, int, int], axis: int) -> np.ndarray:
    """Signed crossings accumulated along +axis at the voxel centres (0 outside, ±1 inside a closed mesh).
    ``v`` is in voxel units: voxel (i, j, k) has its centre at (i, j, k)."""
    u, w = [a for a in range(3) if a != axis]
    acc = np.zeros(shape, dtype=np.float32)
    acc = np.moveaxis(acc, (u, w, axis), (0, 1, 2))
    nu, nw, na = acc.shape
    tri = v[f]
    jitter = 1e-4 * np.array([0.37, 0.61])                      # rays never pass exactly through a vertex or an edge
    p = tri[:, :, [u, w]] + jitter
    lo = np.maximum(np.ceil(p.min(1)).astype(int), 0)
    hi = np.minimum(np.floor(p.max(1)).astype(int), [nu - 1, nw - 1])
    area = (p[:, 1, 0] - p[:, 0, 0]) * (p[:, 2, 1] - p[:, 0, 1]) - (p[:, 2, 0] - p[:, 0, 0]) * (p[:, 1, 1] - p[:, 0, 1])
    for t in np.nonzero((np.abs(area) > 1e-12) & (hi >= lo).all(1))[0]:
        gu, gw = np.meshgrid(np.arange(lo[t, 0], hi[t, 0] + 1), np.arange(lo[t, 1], hi[t, 1] + 1), indexing="ij")
        a, b, c = p[t]
        l1 = ((gu - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (gw - a[1])) / area[t]
        l2 = ((b[0] - a[0]) * (gw - a[1]) - (gu - a[0]) * (b[1] - a[1])) / area[t]
        inside = (l1 >= 0) & (l2 >= 0) & (l1 + l2 <= 1)
        if not inside.any():
            continue
        h = tri[t, 0, axis] + l1 * (tri[t, 1, axis] - tri[t, 0, axis]) + l2 * (tri[t, 2, axis] - tri[t, 0, axis])
        k = np.clip(np.ceil(h[inside]).astype(int), 0, na - 1)
        np.add.at(acc, (gu[inside], gw[inside], k), np.sign(area[t]))
    return np.moveaxis(np.cumsum(acc, axis=2), (0, 1, 2), (u, w, axis))


def solid_from_mesh(vertices: np.ndarray, faces: np.ndarray, voxel: float, pad: int = 6
                    ) -> tuple[np.ndarray, np.ndarray]:
    """(occupancy, origin): the voxels inside a mesh that may have small holes and doubled faces. A voxel is inside
    when at least two of the three axis directions say so. Voxel (i, j, k) has its centre at origin + voxel·(i, j, k)."""
    v = np.asarray(vertices, dtype=float)
    origin = v.min(0) - pad * voxel
    shape = tuple(int(n) for n in np.ceil((v.max(0) - origin) / voxel).astype(int) + pad + 1)
    g = (v - origin) / voxel
    votes = np.zeros(shape, dtype=np.int8)
    for axis in range(3):
        votes += np.abs(_winding_along(g, faces, (shape[0], shape[1], shape[2]), axis)) > 0.5
    return votes >= 2, origin


def opening(solid: np.ndarray, radius: float, voxel: float) -> np.ndarray:
    """Morphological opening with a ball: keeps what a ball of ``radius`` fits into (the belly), drops thin parts."""
    core = ndimage.distance_transform_edt(solid) * voxel >= radius
    if not core.any():
        return np.zeros_like(solid)
    out: np.ndarray = (ndimage.distance_transform_edt(~core) * voxel <= radius) & solid
    return out


def surface_nets(field: np.ndarray, iso: float) -> tuple[np.ndarray, np.ndarray]:
    """Surface of {field > iso} (naive surface nets): vertices in grid units and outward-facing triangles."""
    s = field > iso
    nx, ny, nz = field.shape
    corners = [(i, j, k) for i in (0, 1) for j in (0, 1) for k in (0, 1)]
    sub = [s[i:nx - 1 + i, j:ny - 1 + j, k:nz - 1 + k] for i, j, k in corners]
    count = np.sum(sub, axis=0)
    cells = np.argwhere((count > 0) & (count < 8))
    index = np.full((nx - 1, ny - 1, nz - 1), -1, dtype=np.int64)
    index[tuple(cells.T)] = np.arange(len(cells))
    total, hits = np.zeros((len(cells), 3)), np.zeros(len(cells))
    for a in range(8):
        for axis in range(3):
            ca = np.array(corners[a])
            if ca[axis] == 1:
                continue
            cb = ca.copy()
            cb[axis] = 1
            fa, fb = field[tuple((cells + ca).T)], field[tuple((cells + cb).T)]
            cross = (fa > iso) != (fb > iso)
            u = np.where(cross, (iso - fa) / np.where(cross, fb - fa, 1.0), 0.0)
            pt = ca + u[:, None] * (cb - ca)
            total[cross] += pt[cross]
            hits += cross
    verts = cells + total / hits[:, None]
    faces = []
    for axis in range(3):
        au, aw = (axis + 1) % 3, (axis + 2) % 3
        low = [slice(1, n - 1) for n in field.shape]
        low[axis] = slice(0, field.shape[axis] - 1)
        high = list(low)
        high[axis] = slice(1, field.shape[axis])
        s0, s1 = s[tuple(low)], s[tuple(high)]
        start = np.array([x.start for x in low])
        for flag, rising in ((s1 & ~s0, True), (s0 & ~s1, False)):
            e = np.argwhere(flag) + start                      # the edge from e to e + axis changes sign
            du, dw = np.eye(3, dtype=int)[au], np.eye(3, dtype=int)[aw]
            q = [index[tuple((e - x).T)] for x in (du + dw, dw, 0 * du, du)]
            if rising:                                         # outside on the low side: normal towards -axis
                q = q[::-1]
            faces += [np.stack([q[0], q[1], q[2]], 1), np.stack([q[0], q[2], q[3]], 1)]
    return verts, np.vstack(faces)


def smooth_mesh(vertices: np.ndarray, faces: np.ndarray, passes: int = 6) -> np.ndarray:
    """Taubin smoothing (alternating shrink and grow steps, so that the volume is nearly kept)."""
    v = vertices.copy()
    e = np.unique(np.sort(np.vstack([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]]), axis=1), axis=0)
    deg = np.bincount(e.ravel(), minlength=len(v)).astype(float)[:, None]
    for i in range(2 * passes):
        s = np.zeros_like(v)
        np.add.at(s, e[:, 0], v[e[:, 1]])
        np.add.at(s, e[:, 1], v[e[:, 0]])
        v += (0.5 if i % 2 == 0 else -0.52) * (s / np.maximum(deg, 1.0) - v)
    return v


def mesh_volume(v: np.ndarray, f: np.ndarray) -> float:
    return float(np.einsum("ij,ij->i", v[f[:, 0]], np.cross(v[f[:, 1]], v[f[:, 2]])).sum() / 6.0)


def belly_surface(belly: np.ndarray, origin: np.ndarray, voxel: float, sigma: float, step: int
                  ) -> tuple[np.ndarray, np.ndarray]:
    """Smooth closed surface of a voxel solid, with the solid's volume (the iso level is chosen for that)."""
    soft = ndimage.gaussian_filter(belly.astype(np.float32), sigma / voxel)
    lo, hi = 0.05, 0.95
    for _ in range(18):
        iso = 0.5 * (lo + hi)
        lo, hi = (iso, hi) if (soft > iso).sum() > belly.sum() else (lo, iso)
    field = soft[::step, ::step, ::step]
    v, f = surface_nets(field, 0.5 * (lo + hi))
    v = smooth_mesh(v, f)
    return origin + voxel * step * v, f


# ---------------- curves ----------------
def clean_path(points: np.ndarray) -> np.ndarray:
    """The path without points closer than MIN_STEP_M to the last kept one; both ends stay."""
    p = np.asarray(points, dtype=float)
    keep = [p[0]]
    for q in p[1:]:
        if np.linalg.norm(q - keep[-1]) > MIN_STEP_M:
            keep.append(q)
    if len(keep) == 1:
        keep.append(p[-1])
    keep[-1] = p[-1]
    return np.array(keep)


def curve_at(fr: Frames, arc: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """(position, tangent, normal, binormal) at arc lengths (rounded corners; straight beyond the ends)."""
    p, cum, t, n, _ = fr
    arc = np.asarray(arc, dtype=float)
    lc = np.clip(arc, 0.0, cum[-1])
    i = np.clip(np.searchsorted(cum, lc, side="right") - 1, 0, len(cum) - 2)
    seg = cum[i + 1] - cum[i]
    x = np.clip(lc - cum[i], 0.0, seg)
    d = (p[i + 1] - p[i]) / seg[:, None]
    c = np.minimum(CORNER_M, 0.5 * seg)

    def bend(ti: np.ndarray, dist: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        e = ti / np.maximum((ti * d).sum(1), CORNER_MIN_COS)[:, None] - d
        r = np.minimum(dist / c, 1.0)
        return e, (dist * (1 - r) ** 2)[:, None], ((1 - r) * (1 - 3 * r))[:, None]
    e0, f0, g0 = bend(t[i], x)
    e1, f1, g1 = bend(t[i + 1], seg - x)
    q = p[i] + d * x[:, None] + e0 * f0 - e1 * f1
    tt = d + e0 * g0 + e1 * g1
    tt /= np.linalg.norm(tt, axis=1, keepdims=True)
    u = (x / seg)[:, None]
    nn = n[i] + u * (n[i + 1] - n[i])
    nn = nn - tt * (nn * tt).sum(1, keepdims=True)
    nn /= np.linalg.norm(nn, axis=1, keepdims=True)
    return q + tt * (arc - lc)[:, None], tt, nn, np.cross(tt, nn)


def guide_path(paths: list[np.ndarray], length: float) -> np.ndarray:
    """Mean of several paths over their first ``length`` metres (GUIDE_POINTS equal arc-length steps)."""
    out = np.zeros((GUIDE_POINTS, 3))
    for path in paths:
        p = np.asarray(path, dtype=float)
        cum = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])
        at = np.linspace(0.0, length, GUIDE_POINTS)
        out += np.column_stack([np.interp(at, cum, p[:, k]) for k in range(3)])
    return out / len(paths)


def path_length(path: np.ndarray) -> float:
    return float(np.linalg.norm(np.diff(np.asarray(path, dtype=float), axis=0), axis=1).sum())


# ---------------- binding and reconstruction ----------------
@dataclass
class Tissue:
    """Vertices bound to curves: see the placement rule in the module docstring."""
    curve: np.ndarray       # (N,) curve index
    arc: np.ndarray         # (N,) l0: arc length at binding (m)
    gain: np.ndarray        # (N,) g
    weight: np.ndarray      # (N,) w
    offset: np.ndarray      # (N, 3) along (tangent, normal, binormal)
    centre: np.ndarray      # (N, 2) belly axis in (normal, binormal)
    normal: np.ndarray      # (N, 3) surface normal along (tangent, normal, binormal)


def project(vertices: np.ndarray, fr: Frames, samples: int = 400) -> np.ndarray:
    """Arc length of the nearest curve point per vertex (dense samples of the rounded curve, then refined)."""
    arcs = np.linspace(0.0, fr[1][-1], samples)
    pts = curve_at(fr, arcs)[0]
    d2 = ((vertices[:, None, :] - pts[None]) ** 2).sum(2)
    j = d2.argmin(1)
    step = arcs[1]
    k = np.clip(j, 1, samples - 2)
    a, b, c = (d2[np.arange(len(j)), k + o] for o in (-1, 0, 1))
    curv = a - 2 * b + c
    shift = np.where(curv > 1e-15, 0.5 * (a - c) / np.where(curv > 1e-15, curv, 1.0), 0.0)
    arc = np.where(j == k, arcs[k] + np.clip(shift, -0.5, 0.5) * step, arcs[j])
    return np.asarray(arc)


def to_local(vectors: np.ndarray, t: np.ndarray, n: np.ndarray, b: np.ndarray) -> np.ndarray:
    return np.stack([(vectors * t).sum(1), (vectors * n).sum(1), (vectors * b).sum(1)], axis=1)


def smoothstep(x: np.ndarray) -> np.ndarray:
    u = np.clip(x, 0.0, 1.0)
    return u * u * (3 - 2 * u)


def bind_belly(vertices: np.ndarray, normals: np.ndarray, fr: Frames, curve: int
               ) -> tuple[Tissue, tuple[float, float], np.ndarray]:
    """Bind a belly surface to one curve. Returns the binding, the belly's arc range (start, end) and its axis:
    rows (arc, n, b) of the slice centres."""
    arc = project(vertices, fr)
    q, t, n, b = curve_at(fr, arc)
    off = to_local(vertices - q, t, n, b)
    along = arc + off[:, 0]                                    # includes what lies beyond the curve's ends
    start, end = float(np.percentile(along, 0.5)), float(np.percentile(along, 99.5))
    length = max(end - start, 1e-6)
    edges = np.linspace(start, end, 13)
    mid = 0.5 * (edges[1:] + edges[:-1])
    rows = []
    for k in range(12):
        sel = (along >= edges[k]) & (along <= edges[k + 1])
        if sel.sum() >= 6:                                     # middle of the extent: independent of vertex density
            rows.append([mid[k], *(0.5 * (off[sel, 1:].min(0) + off[sel, 1:].max(0)))])
    axis = np.array(rows) if rows else np.array([[0.5 * (start + end), *off[:, 1:].mean(0)]])
    if len(axis) >= 3:                                         # light smoothing between neighbouring slices
        pad = np.vstack([axis[:1], axis, axis[-1:]])
        axis = np.column_stack([axis[:, 0], 0.25 * pad[:-2, 1:] + 0.5 * pad[1:-1, 1:] + 0.25 * pad[2:, 1:]])
    centre = np.column_stack([np.interp(along, axis[:, 0], axis[:, k]) for k in (1, 2)])
    u = (along - start) / length
    weight = smoothstep(u / 0.2) * smoothstep((1 - u) / 0.2)
    return Tissue(np.full(len(arc), curve), arc, np.clip(u, 0.0, 1.0), weight, off, centre,
                  to_local(normals, t, n, b)), (start, end), axis


def tube(arcs: np.ndarray, radii: np.ndarray, centres: np.ndarray, gain: float, curve: int, sides: int = 10
         ) -> tuple[Tissue, np.ndarray]:
    """A round tendon tube: rings at ``arcs`` with ``radii`` and centres (n, b) off the curve, closed at both ends."""
    m = len(arcs)
    ang = 2 * np.pi * np.arange(sides) / sides
    ring = np.column_stack([np.zeros(sides), np.cos(ang), np.sin(ang)])
    off = np.vstack([np.column_stack([np.zeros(sides), centres[i] + radii[i] * ring[:, 1:]]) for i in range(m)]
                    + [[0.0, *centres[0]], [0.0, *centres[-1]]])
    nrm = np.vstack([np.tile(ring, (m, 1)), [[-1.0, 0, 0], [1.0, 0, 0]]])
    arc = np.concatenate([np.repeat(arcs, sides), [arcs[0], arcs[-1]]])
    f = []
    for i in range(m - 1):
        for k in range(sides):
            a0, a1 = i * sides + k, i * sides + (k + 1) % sides
            f += [[a0, a1, a1 + sides], [a0, a1 + sides, a0 + sides]]
    first, last = m * sides, m * sides + 1
    for k in range(sides):
        f += [[first, (k + 1) % sides, k], [last, (m - 1) * sides + k, (m - 1) * sides + (k + 1) % sides]]
    count = len(arc)
    return Tissue(np.full(count, curve), arc, np.full(count, gain), np.zeros(count), off,
                  np.zeros((count, 2)), nrm), np.array(f)


def place(tissue: Tissue, curves: list[Frames], length_change: np.ndarray, belly_length: np.ndarray
          ) -> tuple[np.ndarray, np.ndarray]:
    """Vertices and unit normals on new curves (one entry per curve in every list)."""
    out = np.zeros((len(tissue.arc), 3))
    nrm = np.zeros_like(out)
    for k, fr in enumerate(curves):
        sel = tissue.curve == k
        if not sel.any():
            continue
        q, t, n, b = curve_at(fr, tissue.arc[sel] + tissue.gain[sel] * length_change[k])
        lam = np.clip(1 + length_change[k] / belly_length[k], LAM_MIN, LAM_MAX) if belly_length[k] > 0 else 1.0
        widen = (1 + tissue.weight[sel] * (lam ** -0.5 - 1))[:, None]
        off, c = tissue.offset[sel], tissue.centre[sel]
        side = c + (off[:, 1:] - c) * widen
        out[sel] = q + t * off[:, :1] + n * side[:, :1] + b * side[:, 1:]
        w = tissue.normal[sel]
        nn = t * w[:, :1] + n * w[:, 1:2] + b * w[:, 2:]
        nrm[sel] = nn / np.maximum(np.linalg.norm(nn, axis=1, keepdims=True), 1e-15)
    return out, nrm


def merge(parts: list[tuple[Tissue, np.ndarray]]) -> tuple[Tissue, np.ndarray]:
    """One vertex list and one face list from several parts."""
    base = np.cumsum([0] + [len(t.arc) for t, _ in parts])
    faces = np.vstack([f + base[i] for i, (_, f) in enumerate(parts)])
    names = ("curve", "arc", "gain", "weight", "offset", "centre", "normal")
    return Tissue(*(np.concatenate([getattr(t, name) for t, _ in parts]) for name in names)), faces
