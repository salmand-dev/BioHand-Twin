"""M3: neural control layer. It may only set excitation; MuJoCo keeps muscle force and activation."""

import itertools
import json
import re
from pathlib import Path

import numpy as np
import pytest
import yaml

from neuromuscular.controllers import SynergyController
from neuromuscular.motor_units import MotorUnitPool, normalised_force
from neuromuscular.reflexes import ContactLimiter, ForceFeedback, StretchReflex
from neuromuscular.safeguards import Safeguards
from neuromuscular.sensors import ChannelSpec, DelayLine, dead_zone
from simulation.myosim_source import DEFAULT_MYOSIM_DIR

ROOT = Path(__file__).resolve().parents[1]
SOURCE = yaml.safe_load((ROOT / "data/sources/potvin_fuglevand2017_motor_units.yaml").read_text(encoding="utf-8"))
RECORDED = json.loads((ROOT / "reports/M3/neural_experiments.json").read_text(encoding="utf-8"))
needs_model = pytest.mark.skipif(not (DEFAULT_MYOSIM_DIR / "myo_sim").is_dir(), reason="third_party/myo_sim not cloned")


@pytest.fixture(scope="module")
def pool():
    return MotorUnitPool()


# ---------- motor-unit pool (Potvin & Fuglevand 2017, eqs 1-7) ----------

def test_pool_reproduces_the_articles_stated_values(pool):
    c = SOURCE["checks"]
    assert pool.F_max == pytest.approx(c["max_force_units"], abs=0.5)
    assert 0.4 * pool.F_max == pytest.approx(c["force_40pct_units"], abs=0.2)
    assert pool.RTE[59] == pytest.approx(c["RTE_60"], abs=0.005)
    assert pool.firing_rates(20.0)[59] == pytest.approx(c["R_60_at_E20_imp_s"], abs=0.005)
    assert pool.RTE[-1] / pool.E_max == pytest.approx(c["last_recruited_fraction_of_Emax"], abs=5e-4)
    assert pool.E_max == pytest.approx(SOURCE["pool"]["E_max"])
    # the documented discrepancy stays visible rather than being tuned away
    assert pool.total_force(1.0) == pytest.approx(c["min_force_at_E1"]["equations_give_units"], abs=1e-3)


def test_pool_parameters_come_from_the_source_file(pool):
    p = SOURCE["pool"]
    assert pool.P[0] == 1.0 and pool.P[-1] == pytest.approx(p["RP"])
    assert pool.CT[0] == pytest.approx(p["CT_first_s"]) and pool.CT[-1] == pytest.approx(p["CT_last_s"])
    assert pool.maxR[0] == pytest.approx(p["maxR_first_imp_s"]) and pool.maxR[-1] == pytest.approx(p["maxR_last_imp_s"])
    assert len(pool.P) == p["n_units"]
    assert SOURCE["source"]["licence"] == "CC BY 4.0" and SOURCE["source"]["md5"]


def test_only_the_chosen_reading_reproduces_the_maximum_force(pool):
    """The unstated CT and maxR forms: of 3 x 3 readings, only the implemented one gives 2216 units."""
    i = np.arange(1, 121)
    p, rte = pool.P, pool.RTE
    cts = {"power_law": pool.CT, "linear_index": 0.090 - 0.060 * (i - 1) / 119, "linear_P": 0.090 - 0.060 * (p - 1) / 99}
    maxrs = {"linear_rte": pool.maxR, "linear_index": 35 - 10 * (i - 1) / 119, "rte_over_rten": 35 - 10 * rte / rte[-1]}
    hits = []
    for cn, ct in cts.items():
        for mn, maxr in maxrs.items():
            rate = np.where(67.0 >= rte, np.minimum(67.0 - rte + 8.0, maxr), 0.0)
            if abs(np.sum(normalised_force(rate * ct) * p) - SOURCE["checks"]["max_force_units"]) < 0.5:
                hits.append((cn, mn))
    assert hits == [("power_law", "linear_rte")]


def test_force_frequency_relation_is_continuous_and_bounded():
    assert normalised_force(0.4) == pytest.approx(1 - np.exp(-2 * 0.4**3), abs=1e-3)   # both pieces meet
    nr = np.linspace(0, 10, 1001)
    nf = normalised_force(nr)
    assert np.all(np.diff(nf) >= 0) and nf[0] == 0 and nf[-1] <= 1


def test_size_principle_and_rate_coding(pool):
    assert np.all(np.diff(pool.RTE) > 0) and np.all(np.diff(pool.P) > 0)      # weak units recruited first
    rates = pool.firing_rates(30.0)
    on = rates > 0
    assert on[: on.sum()].all()                                                # recruited units are a prefix
    assert rates[on].min() >= SOURCE["pool"]["minR_imp_s"] and np.all(rates <= pool.maxR)


def test_drive_to_excitation_map(pool):
    d = np.linspace(0, 1, 501)
    u = pool.excitation_from_drive(d)
    assert u[0] == 0 and u[-1] == pytest.approx(1.0) and np.all(np.diff(u) >= 0)
    assert pool.excitation_from_drive(0.9 / pool.E_max) == 0                    # below the first threshold
    for target in (0.01, 0.2, 0.5, 0.9):
        drive = pool.drive_for_excitation(target)
        assert pool.excitation_from_drive(drive) >= target - 1e-12
        assert pool.excitation_from_drive(drive - 0.01 / pool.E_max) < target  # smallest drive on the 0.01 grid


# ---------- sensors, reflexes, safeguards (no model needed) ----------

def test_leaving_out_silent_muscles_changes_no_excitation(pool):
    rng = np.random.default_rng(0)
    for _ in range(200):
        d = np.where(rng.random(45) < 0.4, rng.uniform(0, 1, 45), rng.uniform(0, 1.2 / pool.E_max, 45))
        assert np.array_equal(pool.excitation_from_drive(d), pool.total_force(d * pool.E_max) / pool.F_max)


def test_safeguards_find_a_bad_command_and_a_bad_state():
    ranges, limited = np.array([[-1.0, 1.0], [-1.0, 1.0]]), np.array([True, True])
    for q, v, event in (([np.nan, 0], [0, 0], "diverged_non_finite"), ([0, 0], [np.inf, 0], "diverged_non_finite"),
                        ([0, 0], [0, -200.0], "diverged_velocity")):
        g = Safeguards()
        assert not g.check(np.array(q, dtype=float), np.array(v, dtype=float), ranges, limited) and g.events == {event: 1}
    g = Safeguards()
    fine = np.array([0.0, 0.5, 1.0])
    assert np.array_equal(g.limit(fine, np.zeros(3), 0.0005, None), fine) and g.events == {}


def test_delay_line_and_dead_zone():
    line = DelayLine(3)
    out = [float(line.push(np.array([k]))[0]) for k in range(6)]
    assert out == [0, 0, 0, 0, 1, 2]
    assert [float(DelayLine(0).push(np.array([k]))[0]) for k in range(3)] == [0, 1, 2]
    assert np.allclose(dead_zone(np.array([-2.0, -0.5, 0.5, 2.0]), 1.0), [-1, 0, 0, 1])
    with pytest.raises(ValueError):
        ChannelSpec(delay_steps=-1)


def test_reflex_signs():
    sensed = {"muscle_length": np.array([1.0, 1.0]), "muscle_velocity": np.array([0.5, -0.5]),
              "muscle_force": np.array([0.3, 0.05]), "contact": np.array([4.0])}
    stretch = StretchReflex(velocity_gain=1.0, length_gain=2.0)
    stretch.reset()
    assert np.allclose(stretch(sensed, np.zeros(2)), [0.5, 0.0])           # lengthening only, reference = first
    sensed["muscle_length"] = np.array([1.1, 0.9])
    assert np.allclose(stretch(sensed, np.zeros(2)), [0.5 + 0.2, 0.0])
    assert np.allclose(ForceFeedback(gain=0.5, threshold=0.1)(sensed, np.zeros(2)), [-0.1, 0.0])
    assert np.allclose(ContactLimiter(limit_N=2.0)(sensed, np.array([0.4, 0.2])), [-0.2, -0.1])


def test_safeguards_limit_and_detect():
    g = Safeguards(max_rate_per_s=5.0)
    u = g.limit(np.array([1.5, -0.2, np.nan, 0.9]), np.zeros(4), 0.002, None)
    assert np.allclose(u, [0.01, 0.0, 0.0, 0.01])
    assert g.events == {"non_finite_command": 1, "clipped": 2, "rate_limited": 2}
    capped = Safeguards(max_tension_fraction=0.5).limit(np.array([0.8]), np.zeros(1), 0.002, np.array([1.0]))
    assert capped == pytest.approx([0.4])
    ranges, lim = np.array([[0.0, 1.0]]), np.array([True])
    assert g.check(np.array([0.5]), np.array([0.0]), ranges, lim)
    assert not g.check(np.array([np.nan]), np.array([0.0]), ranges, lim)
    assert not g.check(np.array([0.5]), np.array([1e3]), ranges, lim)
    g.check(np.array([1.2]), np.array([0.0]), ranges, lim)
    assert g.events["joint_limit_exceeded"] == 1


def test_synergy_weights_must_be_bounded():
    with pytest.raises(ValueError):
        SynergyController(np.array([[1.5]]), lambda t: np.ones(1))
    s = SynergyController(np.array([[1.0, 0.0], [0.5, 1.0]]), lambda t: np.array([0.2, 0.4]))
    assert np.allclose(s.command(None, type("D", (), {"time": 0.0})(), None, 0), [0.2, 0.5])


def test_package_writes_only_ctrl():
    """The loop writes data.ctrl and nothing else; no applied forces or model parameters anywhere."""
    written, forbidden = set(), []
    pattern = re.compile(r"\bdata\.(\w+)\s*(\[[^\]]*\])?\s*[+\-*/]?=(?!=)")
    bad = re.compile(r"\b(qfrc_applied|xfrc_applied|actuator_gainprm|actuator_biasprm|actuator_dynprm|act)"
                     r"\s*(\[[^\]]*\])?\s*[+\-*/]?=(?!=)")
    for p in (ROOT / "neuromuscular").glob("*.py"):
        for i, line in enumerate(p.read_text(encoding="utf-8").splitlines(), 1):
            code = line.split("#")[0]
            written.update(m.group(1) for m in pattern.finditer(code))
            if bad.search(code):
                forbidden.append(f"{p.name}:{i}")
    assert written == {"ctrl"}
    assert forbidden == []


# ---------- loop on the model ----------

@pytest.fixture(scope="module")
def wrist():
    import importlib.util
    import sys
    sys.path.insert(0, str(ROOT / "scripts"))
    spec = importlib.util.spec_from_file_location("m3x", ROOT / "scripts" / "m3_neural_experiments.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    model, braced = mod.wrist_plant()
    return mod, model, braced


@needs_model
def test_loop_with_nothing_enabled_equals_mj_step(wrist):
    import mujoco

    from neuromuscular.controllers import OpenLoop
    from neuromuscular.loop import NeuromuscularLoop
    _, m, _ = wrist
    rng = np.random.default_rng(5)
    steps = round(0.6 / m.opt.timestep)
    table = rng.uniform(0, 1, (300, m.nu))

    def schedule(t):
        return table[min(int(t / 0.002 + 1e-9), 299)]

    d_loop = mujoco.MjData(m)
    NeuromuscularLoop(m, OpenLoop(schedule), feedback=False).run(d_loop, 0.6)
    d_ref = mujoco.MjData(m)
    mujoco.mj_forward(m, d_ref)
    for _ in range(steps):
        d_ref.ctrl[:] = schedule(d_ref.time)
        mujoco.mj_step(m, d_ref)
    assert np.array_equal(d_loop.qpos, d_ref.qpos) and np.array_equal(d_loop.act, d_ref.act)


@needs_model
def test_feedback_switch(wrist):
    import mujoco

    from neuromuscular.controllers import PIDStaticOpt
    from neuromuscular.loop import NeuromuscularLoop
    from neuromuscular.sensors import SensorSuite
    mod, m, braced = wrist
    spec = ChannelSpec()
    for feedback in (False, True):
        sensors = SensorSuite(m, {"joint_position": spec, "joint_velocity": spec, "muscle_velocity": spec,
                                  "muscle_length": spec})
        ctrl = PIDStaticOpt(mod.TARGET, 20.0, 0.0, 1.0, braced=braced)
        loop = NeuromuscularLoop(m, ctrl, sensors, reflexes=[StretchReflex(1.0)], feedback=feedback)
        log = loop.run(mujoco.MjData(m), 0.2)
        a = log.arrays()
        if not feedback:
            assert sensors.reads == 0 and not a["reflex_drive"].any()
            assert np.allclose(a["ctrl"][1:], ctrl.u_ff)                 # feedforward only
        else:
            assert sensors.reads == round(0.2 / m.opt.timestep) and a["reflex_drive"].any()
    with pytest.raises(ValueError):
        NeuromuscularLoop(m, PIDStaticOpt(mod.TARGET, 1.0, 0.0, 0.1), sensors=None, feedback=True)


@needs_model
def test_sensor_delay_and_seeded_noise(wrist):
    import mujoco

    from neuromuscular.sensors import SensorSuite
    _, m, _ = wrist
    d = mujoco.MjData(m)
    suite = SensorSuite(m, {"joint_position": ChannelSpec(delay_steps=4)})
    true, out = [], []
    for k in range(10):
        d.qpos[m.joint("flexion_r").id] = 0.01 * k
        true.append(suite.true_values(d, 0.0)["joint_position"].copy())
        out.append(suite.read(d)["joint_position"])
    assert np.allclose(out[9], true[5]) and np.allclose(out[2], true[0])
    noisy = [SensorSuite(m, {"joint_position": ChannelSpec(noise_std=0.01)}, seed=3).read(d)["joint_position"]
             for _ in range(2)]
    assert np.array_equal(noisy[0], noisy[1]) and not np.allclose(noisy[0], true[9])


@needs_model
def test_muscle_force_stays_mujocos(wrist):
    """With reflexes and the pool running, force = MuJoCo's own gain*act + bias, and the model is unchanged."""
    import mujoco

    from neuromuscular.controllers import OpenLoop
    from neuromuscular.loop import NeuromuscularLoop
    from neuromuscular.sensors import SensorSuite
    from simulation.api import model_fingerprint_exact as model_fingerprint
    _, m, _ = wrist
    before = model_fingerprint(m)
    spec = ChannelSpec(delay_steps=3)
    loop = NeuromuscularLoop(m, OpenLoop(lambda t: np.full(m.nu, 0.3)),
                             SensorSuite(m, {"muscle_velocity": spec, "muscle_length": spec, "muscle_force": spec}),
                             reflexes=[StretchReflex(1.0, 2.0), ForceFeedback(0.5)], pool=MotorUnitPool())
    d = mujoco.MjData(m)
    loop.run(d, 0.3)
    mujoco.mj_forward(m, d)
    for a in range(m.nu):
        lr = m.actuator_lengthrange[a]
        gain = mujoco.mju_muscleGain(d.actuator_length[a], d.actuator_velocity[a], lr, m.actuator_acc0[a],
                                     m.actuator_gainprm[a, :9])
        bias = mujoco.mju_muscleBias(d.actuator_length[a], lr, m.actuator_acc0[a], m.actuator_biasprm[a, :9])
        assert d.actuator_force[a] == pytest.approx(gain * d.act[a] + bias, rel=1e-9, abs=1e-12)
    assert model_fingerprint(m) == before


@needs_model
def test_recorded_evidence_reproduces(wrist):
    mod, m, braced = wrist
    rec = RECORDED["delay_sweep_ms"]["20"]["nominal"]
    now = mod.rounded(mod.tracking(m, m, braced, RECORDED["gain_selection"]["selected"], feedback=True, delay_ms=20))
    for key in ("rms_error_rad_0p5_to_2s", "overshoot_fraction", "late_peak_to_peak_rad"):
        assert now[key] == pytest.approx(rec[key], abs=1e-6), key


# ---------- recorded M3 evidence ----------

def test_recorded_pool_values_match_the_article():
    p = RECORDED["motor_unit_pool"]
    assert p["max_force_units"] == pytest.approx(SOURCE["checks"]["max_force_units"], abs=0.5)
    assert p["R_60_at_E20_imp_s"] == pytest.approx(SOURCE["checks"]["R_60_at_E20_imp_s"], abs=0.005)


def test_gains_follow_the_preset_rule():
    sel = RECORDED["gain_selection"]
    eligible = [g for g in sel["grid"] if g["overshoot_fraction"] < 0.10]
    best = min(eligible, key=lambda g: g["rms_error_rad"])
    assert {k: best[k] for k in ("kp", "ki", "kd")} == sel["selected"]
    assert len(sel["grid"]) == 18


def test_closed_loop_beats_open_loop_on_every_plant():
    for plant, r in RECORDED["open_vs_closed_loop"].items():
        assert r["closed_loop"]["rms_error_rad_0p5_to_2s"] < r["open_loop"]["rms_error_rad_0p5_to_2s"], plant
        assert r["closed_loop"]["final_error_rad"] < r["open_loop"]["final_error_rad"], plant
    stiff = RECORDED["open_vs_closed_loop"]["wrist_stiffness_x1.5"]
    assert stiff["closed_loop_ki10"]["final_error_rad"] < stiff["closed_loop"]["final_error_rad"]   # integral helps


def test_delay_sweep_is_finite_and_degrades():
    sweep = RECORDED["delay_sweep_ms"]
    for dl, plants in sweep.items():
        for r in plants.values():
            assert r["completed"] and r["finite"], dl
    rms = [sweep[str(d)]["nominal"]["rms_error_rad_0p5_to_2s"] for d in (0, 10, 20, 30, 50, 80, 120)]
    assert all(b > a for a, b in itertools.pairwise(rms))


def test_reflex_results_as_reported():
    r = RECORDED["reflex_perturbation"]
    assert r["stretch_delay_0ms"]["peak_response_rad"] < r["no_feedback"]["peak_response_rad"]
    assert r["stretch_delay_30ms"]["peak_response_rad"] > r["no_feedback"]["peak_response_rad"]   # delayed: amplifies
    sweep = RECORDED["reflex_gain_delay_sweep"]["results"]
    for name, s in sweep.items():
        assert s["finite"], name
        if s["delay_ms"] == 0:
            assert s["peak_response_rad"] < r["no_feedback"]["peak_response_rad"], name
    assert RECORDED["reflex_gain_delay_sweep"]["added_after_first_run"] is True


def test_rate_limit_and_model_unchanged_recorded():
    rl = RECORDED["rate_limit"]
    assert rl["rate_limit_5_per_s"]["max_excitation_rate_per_s"] <= 5.0 + 1e-6
    assert rl["unlimited"]["max_excitation_rate_per_s"] > 5.0
    assert RECORDED["model_fingerprint_unchanged"] is True
