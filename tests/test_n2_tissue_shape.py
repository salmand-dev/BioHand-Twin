"""N2: the display model of bellies and tendons (simulation/tissue_shape.py), on SYNTHETIC shapes with known answers."""

import numpy as np
import pytest

from simulation import tissue_shape as ts

BENT = np.array([[0.0, 0.0, 0.0], [0.05, 0.0, 0.0], [0.09, 0.03, 0.0], [0.12, 0.03, 0.03], [0.20, 0.03, 0.03]])
STRAIGHT = np.array([[0.0, 0.0, 0.0], [0.1, 0.0, 0.0], [0.2, 0.0, 0.0]])


def sphere(radius, rings=24, sides=32):
    """A closed sphere: vertices and outward triangles."""
    th = np.linspace(0, np.pi, rings + 1)[1:-1]
    ph = 2 * np.pi * np.arange(sides) / sides
    v = [[radius * np.sin(a) * np.cos(b), radius * np.sin(a) * np.sin(b), radius * np.cos(a)] for a in th for b in ph]
    v += [[0, 0, radius], [0, 0, -radius]]
    f, top, bottom = [], len(v) - 2, len(v) - 1
    for i in range(len(th) - 1):
        for k in range(sides):
            a, b = i * sides + k, i * sides + (k + 1) % sides
            f += [[a, a + sides, b + sides], [a, b + sides, b]]
    for k in range(sides):
        f += [[top, k, (k + 1) % sides], [bottom, (len(th) - 1) * sides + (k + 1) % sides, (len(th) - 1) * sides + k]]
    return np.array(v, dtype=float), np.array(f)


def spindle(fr, start, end, radius, rings=60, sides=24):
    """A closed spindle around a curve between two arc lengths: vertices, outward faces, unit normals (radial)."""
    arcs = np.linspace(start, end, rings)
    r = radius * np.sqrt(np.clip(1 - (2 * (arcs - start) / (end - start) - 1) ** 2, 0, None)) + 1e-5
    tis, f = ts.tube(arcs, r, np.zeros((rings, 2)), 0.0, 0, sides)
    v, n = ts.place(tis, [fr], np.zeros(1), np.zeros(1))
    return v, f, n


# ---------------- source mesh -> belly surface ----------------
def test_solid_has_the_volume_of_the_mesh_and_tolerates_holes_and_doubled_faces():
    v, f = sphere(10.0)
    exact = ts.mesh_volume(v, f)
    assert exact > 0
    solid, origin = ts.solid_from_mesh(v, f, 0.5)
    assert solid.sum() * 0.125 == pytest.approx(exact, rel=0.01)
    centre = origin + 0.5 * np.argwhere(solid).mean(0)
    assert np.allclose(centre, 0, atol=0.02)
    for damaged in (np.delete(f, [100, 101, 700], axis=0), np.vstack([f, f[[100, 101, 700]]])):
        assert ts.solid_from_mesh(v, damaged, 0.5)[0].sum() == pytest.approx(solid.sum(), rel=0.01)


def test_opening_keeps_the_thick_part_and_drops_the_thin_one():
    x, y, z = np.meshgrid(*[np.arange(-30, 31)] * 3, indexing="ij")
    ball = x ** 2 + y ** 2 + z ** 2 <= 12 ** 2
    rod = (y ** 2 + z ** 2 <= 2 ** 2) & (np.abs(x) <= 28)
    kept = ts.opening(ball | rod, 4.0, 1.0)
    assert (kept & ball).sum() > 0.98 * ball.sum()
    assert not kept[np.abs(x) > 16].any()
    assert not ts.opening(rod, 4.0, 1.0).any()


def test_belly_surface_is_closed_outward_and_keeps_the_volume():
    v, f = sphere(10.0)
    solid, origin = ts.solid_from_mesh(v, f, 0.5)
    sv, sf = ts.belly_surface(solid, origin, 0.5, 0.7, 2)
    edges = np.sort(np.vstack([sf[:, [0, 1]], sf[:, [1, 2]], sf[:, [2, 0]]]), axis=1)
    assert (np.unique(edges, axis=0, return_counts=True)[1] == 2).all()          # every edge has two triangles
    assert ts.mesh_volume(sv, sf) == pytest.approx(ts.mesh_volume(v, f), rel=0.02)     # positive: outward
    r = np.linalg.norm(sv, axis=1)
    assert r.min() > 9.6 and r.max() < 10.3


# ---------------- curves ----------------
def test_clean_path_drops_tiny_steps_and_keeps_both_ends():
    p = np.array([[0, 0, 0], [0.05, 0, 0], [0.0501, 0.0002, 0], [0.1, 0, 0], [0.1003, 0, 0]])
    assert np.allclose(ts.clean_path(p), [[0, 0, 0], [0.05, 0, 0], [0.1003, 0, 0]])
    tiny = np.array([[0, 0, 0], [0.0004, 0, 0]])
    assert np.allclose(ts.clean_path(tiny), tiny)
    assert np.allclose(ts.clean_path(BENT), BENT)


def test_curve_passes_through_the_path_points_and_has_orthonormal_frames():
    fr = ts.curve_frames(BENT)
    q, *_ = ts.curve_at(fr, fr[1])
    assert np.allclose(q, BENT, atol=1e-12)
    arc = np.linspace(0.0, fr[1][-1], 2001)
    q, t, n, b = ts.curve_at(fr, arc)
    for x, y in ((t, n), (n, b), (b, t)):
        assert np.allclose((x * y).sum(1), 0, atol=1e-9)
    for x in (t, n, b):
        assert np.allclose(np.linalg.norm(x, axis=1), 1, atol=1e-9)
    assert np.linalg.norm(np.diff(q, axis=0), axis=1).max() < 3 * arc[1]                 # no jump
    turn = np.degrees(np.arccos(np.clip((t[1:] * t[:-1]).sum(1), -1, 1)))
    assert turn.max() < 1.0                                                                # no corner left


def test_curve_tangent_is_the_derivative_of_the_position():
    fr = ts.curve_frames(BENT)
    arc = np.linspace(0.004, fr[1][-1] - 0.004, 300)
    away = np.abs(arc[:, None] - fr[1]).min(1) > 1e-4
    step = 1e-6
    q1, q0 = ts.curve_at(fr, arc + step)[0], ts.curve_at(fr, arc - step)[0]
    num = (q1 - q0) / np.linalg.norm(q1 - q0, axis=1, keepdims=True)
    assert np.abs(num - ts.curve_at(fr, arc)[1])[away].max() < 0.02


def test_project_inverts_curve_at():
    fr = ts.curve_frames(BENT)
    arc = np.linspace(0.01, fr[1][-1] - 0.01, 50)
    q, _, n, _ = ts.curve_at(fr, arc)
    assert np.allclose(ts.project(q + 0.001 * n, fr), arc, atol=5e-4)


def test_guide_is_the_mean_of_the_paths():
    up, down = STRAIGHT + [0, 0.01, 0], STRAIGHT - [0, 0.01, 0]
    g = ts.guide_path([up, down], 0.15)
    assert g.shape == (ts.GUIDE_POINTS, 3) and np.allclose(g[:, 1:], 0)
    assert np.allclose(g[:, 0], np.linspace(0, 0.15, ts.GUIDE_POINTS))


# ---------------- binding and motion ----------------
def test_a_bound_belly_is_rebuilt_exactly_when_nothing_moves():
    fr = ts.curve_frames(BENT)
    v, _, n = spindle(fr, 0.03, 0.15, 0.008)
    tis, (start, end), _ = ts.bind_belly(v, n, fr, 0)
    v1, n1 = ts.place(tis, [fr], np.zeros(1), np.array([end - start]))
    assert np.allclose(v1, v, atol=1e-9) and np.allclose(n1, n, atol=1e-9)
    assert start == pytest.approx(0.03, abs=0.002) and end == pytest.approx(0.15, abs=0.002)
    assert tis.gain.min() == 0 and tis.gain.max() == 1 and tis.weight.max() == pytest.approx(1.0, abs=1e-6)


@pytest.mark.parametrize("change", [-0.03, 0.02])
def test_tendons_keep_their_length_and_the_belly_takes_up_the_change(change):
    """The model's own rule (a MuJoCo muscle has a rigid tendon), and the display rule of constant belly volume."""
    rest = ts.curve_frames(STRAIGHT, np.array([0.0, 1.0, 0.0]))
    now = ts.curve_frames(STRAIGHT * [(0.2 + change) / 0.2, 1, 1], np.array([0.0, 1.0, 0.0]))
    v, f, n = spindle(rest, 0.04, 0.14, 0.008)
    belly, (start, end), _ = ts.bind_belly(v, n, rest, 0)
    near, _ = ts.tube(np.linspace(0, 0.04, 5), np.full(5, 0.001), np.zeros((5, 2)), 0.0, 0)
    far, _ = ts.tube(np.linspace(0.14, 0.2, 7), np.full(7, 0.001), np.zeros((7, 2)), 1.0, 0)
    dl, lb = np.array([change]), np.array([end - start])

    def extent(tis):
        x = ts.place(tis, [now], dl, lb)[0][:, 0]
        return x.min(), x.max()
    assert np.allclose(extent(near), (0.0, 0.04), atol=1e-9)
    assert np.allclose(extent(far), (0.14 + change, 0.2 + change), atol=1e-9)
    assert np.allclose(extent(belly), (0.04, 0.14 + change), atol=1e-3)
    moved = ts.place(belly, [now], dl, lb)[0]
    lam = 1 + change / (end - start)
    middle = belly.weight > 0.999                                # full widening: section area x length is constant
    width = np.linalg.norm(moved[middle, 1:], axis=1) / np.linalg.norm(v[middle, 1:], axis=1)
    assert np.allclose(width, lam ** -0.5, rtol=1e-3)
    assert ts.mesh_volume(moved, f) == pytest.approx(ts.mesh_volume(v, f), rel=0.04)     # the ends widen less


def test_the_length_ratio_of_the_belly_is_limited():
    rest = ts.curve_frames(STRAIGHT)
    v, _, n = spindle(rest, 0.08, 0.12, 0.005)
    belly, (start, end), _ = ts.bind_belly(v, n, rest, 0)
    moved = ts.place(belly, [rest], np.array([-0.035]), np.array([end - start]))[0]
    middle = belly.weight > 0.999
    width = np.linalg.norm(moved[middle, 1:], axis=1) / np.linalg.norm(v[middle, 1:], axis=1)
    assert np.allclose(width, ts.LAM_MIN ** -0.5, rtol=1e-3)


def test_tube_is_closed_and_outward_and_merge_keeps_both_parts():
    a = ts.tube(np.linspace(0.0, 0.1, 6), np.full(6, 0.002), np.zeros((6, 2)), 0.0, 0)
    b = ts.tube(np.linspace(0.1, 0.2, 6), np.full(6, 0.002), np.zeros((6, 2)), 1.0, 0)
    fr = ts.curve_frames(STRAIGHT)
    v, n = ts.place(a[0], [fr], np.zeros(1), np.zeros(1))
    ring = 0.5 * 10 * np.sin(2 * np.pi / 10) * 0.002 ** 2
    assert ts.mesh_volume(v, a[1]) == pytest.approx(ring * 0.1, rel=1e-6)
    assert np.allclose(np.linalg.norm(n, axis=1), 1)
    both, faces = ts.merge([a, b])
    assert len(both.arc) == 2 * len(a[0].arc) and faces.max() == len(both.arc) - 1
    assert set(both.gain) == {0.0, 1.0}
