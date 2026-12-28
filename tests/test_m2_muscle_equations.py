"""M2: docs/MUSCLE_MODEL_EQUATIONS.md is checked against MuJoCo, and the simulation applies no muscle force twice.

The functions below are an independent reference written from the document. They are used only in tests.
"""

import re
from pathlib import Path

import mujoco
import numpy as np
import pytest

from simulation.myosim_source import DEFAULT_MYOSIM_DIR

ROOT = Path(__file__).resolve().parents[1]
needs_model = pytest.mark.skipif(not (DEFAULT_MYOSIM_DIR / "myo_sim").is_dir(), reason="third_party/myo_sim not cloned")
PRM = np.array([0.75, 1.05, 100.0, 200.0, 0.5, 1.6, 1.5, 1.3, 1.2])


def f_length(lt, lmin, lmax):
    if not lmin <= lt <= lmax:
        return 0.0
    a, b = 0.5 * (lmin + 1), 0.5 * (1 + lmax)
    if lt <= a:
        return 0.5 * ((lt - lmin) / (a - lmin)) ** 2
    if lt <= 1:
        return 1 - 0.5 * ((1 - lt) / (1 - a)) ** 2
    if lt <= b:
        return 1 - 0.5 * ((lt - 1) / (b - 1)) ** 2
    return 0.5 * ((lmax - lt) / (lmax - b)) ** 2


def f_velocity(vt, fvmax):
    y = fvmax - 1
    if vt <= -1:
        return 0.0
    if vt <= 0:
        return (vt + 1) ** 2
    if vt <= y:
        return fvmax - (y - vt) ** 2 / y
    return fvmax


def f_passive(lt, lmax):
    b = 0.5 * (1 + lmax)
    if lt <= 1:
        return 0.0
    if lt <= b:
        return 0.5 * ((lt - 1) / (b - 1)) ** 2
    return 0.5 + (lt - b) / (b - 1)


def normalise(length, vel, lr, prm):
    l0 = (lr[1] - lr[0]) / (prm[1] - prm[0])
    return prm[0] + (length - lr[0]) / l0, vel / (l0 * prm[6])


def force(length, vel, act, lr, prm):
    lt, vt = normalise(length, vel, lr, prm)
    return -prm[2] * (act * f_length(lt, prm[4], prm[5]) * f_velocity(vt, prm[8]) + prm[7] * f_passive(lt, prm[5]))


def activation_rate(u, a, tau_act, tau_deact):
    u_c, a_c = min(max(u, 0.0), 1.0), min(max(a, 0.0), 1.0)
    tau = tau_act * (0.5 + 1.5 * a_c) if u_c - a > 0 else tau_deact / (0.5 + 1.5 * a_c)
    return (u_c - a) / tau


def test_force_curves_match_mujoco_functions():
    lr = np.array([0.10, 0.13])
    for length in np.linspace(0.07, 0.17, 41):
        for vel in np.linspace(-0.2, 0.2, 9):
            gain = mujoco.mju_muscleGain(length, vel, lr, 1.0, PRM)
            bias = mujoco.mju_muscleBias(length, lr, 1.0, PRM)
            lt, vt = normalise(length, vel, lr, PRM)
            assert gain == pytest.approx(-PRM[2] * f_length(lt, PRM[4], PRM[5]) * f_velocity(vt, PRM[8]), abs=1e-9)
            assert bias == pytest.approx(-PRM[2] * PRM[7] * f_passive(lt, PRM[5]), abs=1e-9)


def test_activation_dynamics_match_mujoco():
    dyn = np.array([0.01, 0.04, 0.0])
    for u in np.linspace(-0.2, 1.2, 15):
        for a in np.linspace(0.0, 1.0, 11):
            assert mujoco.mju_muscleDynamics(u, a, dyn) == pytest.approx(activation_rate(u, a, 0.01, 0.04), rel=1e-9)


@needs_model
def test_document_matches_running_model():
    """Forces in a running simulation equal the documented equations, and joint torque is moment^T force."""
    from simulation.patches import build_biohand_model
    m = build_biohand_model().model
    d = mujoco.MjData(m)
    rng = np.random.default_rng(3)
    # compare plain ints: on Python 3.13 numpy ints and MuJoCo enums are equal but hash differently in a set
    assert set(m.actuator_dyntype.tolist()) == {int(mujoco.mjtDyn.mjDYN_MUSCLE)}
    assert set(m.actuator_gaintype.tolist()) == {int(mujoco.mjtGain.mjGAIN_MUSCLE)}
    assert set(m.actuator_biastype.tolist()) == {int(mujoco.mjtBias.mjBIAS_MUSCLE)}
    assert np.allclose(m.actuator_gear[:, 0], 1.0)
    for _ in range(5):
        d.ctrl[:] = rng.uniform(0, 1, m.nu)
        for _ in range(50):
            mujoco.mj_step(m, d)
        mujoco.mj_forward(m, d)
        for a in range(m.nu):
            expected = force(d.actuator_length[a], d.actuator_velocity[a], d.act[a], m.actuator_lengthrange[a],
                             m.actuator_gainprm[a])
            assert d.actuator_force[a] == pytest.approx(expected, rel=1e-7, abs=1e-9)
        moment = np.zeros((m.nu, m.nv))
        mujoco.mju_sparse2dense(moment, d.actuator_moment, d.moment_rownnz, d.moment_rowadr, d.moment_colind)
        assert np.allclose(d.qfrc_actuator, moment.T @ d.actuator_force, atol=1e-9)


def test_document_states_the_shared_parameters():
    text = (ROOT / "docs" / "MUSCLE_MODEL_EQUATIONS.md").read_text(encoding="utf-8")
    for needle in ("0.75, 1.05", "0.5, 1.6", "| 1.5 |", "| 1.3 |", "| 1.2 |", "0.01, 0.04", "Millard"):
        assert needle in text, needle


@needs_model
def test_shared_parameters_in_model_match_document():
    from simulation.patches import build_biohand_model
    m = build_biohand_model().model
    assert np.allclose(m.actuator_gainprm[:, [0, 1, 4, 5, 6, 7, 8]], [0.75, 1.05, 0.5, 1.6, 1.5, 1.3, 1.2])
    assert np.allclose(m.actuator_dynprm[:, :3], [0.01, 0.04, 0.0])


def test_simulation_package_applies_no_external_forces():
    """Only MuJoCo's actuators produce muscle force: the simulation package never writes applied forces."""
    pattern = re.compile(r"\b(qfrc_applied|xfrc_applied)\s*(\[[^\]]*\])?\s*[+\-*/]?=")
    hits = [f"{p.name}:{i}" for p in (ROOT / "simulation").glob("*.py")
            for i, line in enumerate(p.read_text(encoding="utf-8").splitlines(), 1) if pattern.search(line)]
    assert hits == []
