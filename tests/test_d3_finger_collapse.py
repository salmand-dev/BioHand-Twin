"""D3: why the index finger collapses in pinch, the posture criterion and the step of 0.5 ms."""

from __future__ import annotations

import copy
import json
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest
import yaml

from simulation.myosim_source import DEFAULT_MYOSIM_DIR

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
pytestmark = pytest.mark.skipif(not (DEFAULT_MYOSIM_DIR / "myo_sim").is_dir(), reason="third_party/myo_sim not cloned")

from d3_finger_collapse import (
    CONTACTS,
    INDEX,
    RUNS,
    add_muscle_stiffness,
    creep,
    fibre_lengths,
    press,
)
from d3_pinch_study import (
    CONTROLLERS,
    FIRST_DRAWS,
    PATCH,
    STEP_PATCH,
    VARIANTS,
    pinch_runs,
    prepared,
)

from simulation.patches import REFERENCE_V1, build_biohand_model
from simulation.stability import growth_rates, stiffness_parts, weakest_direction
from simulation.tasks import evaluate, load_config_v1, passed_without_posture, run_task

RULES = yaml.safe_load((ROOT / "data" / "experiments" / "finger_collapse_v1.yaml").read_text(encoding="utf-8"))
#: a rod on a hinge, standing on end, with a spring of adjustable stiffness
TOWER = """<mujoco><option timestep="0.0005"/><worldbody><body><joint name="a" axis="0 1 0" stiffness="{k}"/>
<geom type="capsule" fromto="0 0 0 0 0 .1" size=".005" mass=".1"/></body></worldbody>
<actuator><motor joint="a"/></actuator></mujoco>"""


@pytest.fixture(scope="module")
def collapse() -> dict:
    return json.loads((ROOT / "reports" / "D3" / "finger_collapse.json").read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def study() -> dict:
    return json.loads((ROOT / "reports" / "D3" / "pinch_study.json").read_text(encoding="utf-8"))


def tower(k: float) -> tuple[mujoco.MjModel, mujoco.MjData]:
    m = mujoco.MjModel.from_xml_string(TOWER.format(k=k))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return m, d


# ---- stability code ----

def test_growth_rate_of_an_inverted_pendulum_is_the_known_one():
    """g = sqrt(m g l / I): the closed formula for a rod that falls over."""
    m, d = tower(0.0)
    length = float(np.linalg.norm(d.xipos[1]))
    inertia = float(m.body_inertia[1].max()) + 0.1 * length ** 2
    expected = np.sqrt(0.1 * 9.81 * length / inertia)
    top = growth_rates(m, d, 1)[0]
    assert top.rate_per_s == pytest.approx(expected, rel=0.01) and not top.flips
    assert list(top.joints) == ["a"]


def test_a_spring_stiffer_than_gravity_stops_the_growth_and_the_data_is_left_alone():
    needed = 0.1 * 9.81 * float(np.linalg.norm(tower(0.0)[1].xipos[1]))
    m, d = tower(2 * needed)
    before = d.qpos.copy(), d.qvel.copy(), d.time
    assert growth_rates(m, d, 1)[0].rate_per_s < 1e-3
    assert growth_rates(*tower(0.5 * needed), 1)[0].rate_per_s > 1.0
    assert np.array_equal(before[0], d.qpos) and np.array_equal(before[1], d.qvel) and before[2] == d.time


def test_stiffness_parts_add_up_to_the_change_of_the_total_torque():
    prep = prepared("pinch", "new")[1]
    m, d = prep.model, mujoco.MjData(prep.model)
    d.qpos[[int(m.joint(j).qposadr[0]) for j in INDEX]] = 0.7
    d.act[:] = 0.1
    mujoco.mj_forward(m, d)
    parts = stiffness_parts(m, d, INDEX)
    dofs = [int(m.joint(j).dofadr[0]) for j in INDEX]

    def torque(e: mujoco.MjData) -> np.ndarray:
        mujoco.mj_forward(m, e)
        return (e.qfrc_actuator + e.qfrc_spring - e.qfrc_bias + e.qfrc_constraint)[dofs]
    up, down = copy.copy(d), copy.copy(d)
    up.qpos[int(m.joint(INDEX[1]).qposadr[0])] += 1e-4
    down.qpos[int(m.joint(INDEX[1]).qposadr[0])] -= 1e-4
    total = sum(parts[k] for k in ("muscles", "springs", "gravity", "contact_and_limits"))
    assert np.allclose(total[:, 1], -(torque(up) - torque(down)) / 2e-4, atol=1e-6)
    assert np.allclose(parts["muscles"], parts["moment_arms"] + parts["muscle_length"])
    springs = m.jnt_stiffness[[m.joint(j).id for j in INDEX]]
    assert np.allclose(np.diag(parts["springs"]), springs, rtol=1e-6)
    weakest, v = weakest_direction(parts)
    assert np.linalg.norm(v) == pytest.approx(1.0) and weakest <= min(np.diag((total + total.T) / 2))


# ---- posture criterion ----

def test_posture_criterion_is_the_one_in_the_rules():
    cfg = load_config_v1("pinch")
    criteria = [c for c in cfg["success"] if c.get("posture")]
    assert [(c["metric"], c["op"], c["value"]) for c in criteria] == [("posture_error_last_0p5s", "<=", RULES["posture_criterion"]["limit_rad"])]


def test_posture_metric_is_the_largest_error_of_any_target_joint():
    cfg = load_config_v1("pinch")
    r = run_task(cfg)
    late = r.column("time_s") >= 1.5
    expected = max(np.abs(r.column(f"q_{j}_rad")[late] - q).max() for j, q in cfg["policy"]["target_angles_rad"].items())
    assert r.metrics["posture_error_last_0p5s"] == pytest.approx(expected, abs=1e-3)     # the window may differ by one sample
    assert not r.success["all_passed"] and passed_without_posture(r.success)


def test_verdict_of_older_studies_leaves_out_the_posture_only():
    metrics = {"finite": True, "warnings": {}, "force": 1.0, "off": 0.9}
    force, off = {"metric": "force", "op": ">=", "value": 0.5}, {"metric": "off", "op": "<=", "value": 0.35, "posture": True}
    success = evaluate(metrics, [force, off])
    assert not success["all_passed"] and passed_without_posture(success)
    assert not passed_without_posture(evaluate({**metrics, "force": 0.1}, [force, off]))
    assert not passed_without_posture(evaluate({**metrics, "finite": False}, [force, off]))


# ---- step ----

def test_step_patch_sets_half_a_millisecond_after_v2():
    both = build_biohand_model(patches=(*REFERENCE_V1, PATCH, STEP_PATCH)).model
    v2 = build_biohand_model(patches=(*REFERENCE_V1, PATCH)).model
    assert both.opt.timestep == 0.0005 and v2.opt.timestep == 0.001
    assert both.opt.integrator == v2.opt.integrator == mujoco.mjtIntegrator.mjINT_EULER
    for field in ("dof_damping", "dof_armature", "jnt_stiffness", "jnt_range", "body_mass", "body_inertia", "actuator_gainprm"):
        assert np.array_equal(getattr(both, field), getattr(v2, field)), field


def test_all_variants_of_the_study_use_the_step_and_differ_only_in_the_friction_setting():
    base = prepared("pinch", "new")[1].model
    for v, contact in VARIANTS.items():
        m = prepared("pinch", v)[1].model
        assert m.opt.timestep == (0.002 if contact is None else 0.0005), v
        if contact is not None:
            assert (m.opt.cone, m.opt.impratio) == contact
            assert np.array_equal(m.pair_solref, base.pair_solref) and np.array_equal(m.dof_damping, base.dof_damping)


def test_controllers_of_the_study_differ_only_in_rate_and_effort_weight():
    plain = prepared("pinch", "new")[0]["policy"]
    assert (plain["control_dt_s"], plain["lambda"]) == (0.01, 0.001)
    for v in VARIANTS:
        if v == "reference":
            assert prepared("pinch", v)[0]["policy"] == load_config_v1("pinch")["policy"]
            continue
        now = prepared("pinch", v)[0]["policy"]
        changed = next((c for end, c in CONTROLLERS.items() if v.endswith(end)), {})
        assert {k: now[k] for k in now if now[k] != plain.get(k)} == changed, v


# ---- parts of the analysis ----

def test_fibre_lengths_come_from_the_named_sources():
    lengths = fibre_lengths()
    assert lengths["FDP2_r"] == 0.0749 and lengths["APB_r"] == 0.0497 and len(lengths) == 13
    assert not {"RI2_r", "LU_RB2_r", "UI_UB2_r"} & set(lengths)


def test_added_muscle_stiffness_pulls_nothing_at_first():
    m = copy.copy(prepared("pinch", "new")[1].model)
    d = mujoco.MjData(m)
    d.act[:] = 0.2
    mujoco.mj_forward(m, d)
    before = d.qfrc_passive.copy()
    add_muscle_stiffness(m, d, 1.0)
    mujoco.mj_forward(m, d)
    assert np.allclose(before, d.qfrc_passive, atol=1e-9)
    t = int(m.actuator_trnid[m.actuator("FDP2_r").id, 0])
    force = -float(d.actuator_force[m.actuator("FDP2_r").id])
    assert m.tendon_stiffness[t] == pytest.approx(23.4 * force / 0.0749, rel=1e-3)


def test_soft_friction_lets_a_held_fingertip_creep(collapse):
    stored = {(c["contact"], c["cone"], c["impratio"]): c["creep_mm_s"] for c in collapse["creep"]}
    assert len(stored) == 2 * len(CONTACTS)
    for pulp, cone, ratio in ((True, "pyramidal", 1.0), (True, "elliptic", 100.0)):
        assert creep((pulp, cone, ratio))["creep_mm_s"] == pytest.approx(stored[("measured pulp", cone, ratio)], rel=0.05)
    assert stored[("measured pulp", "pyramidal", 1.0)] > 100 * stored[("measured pulp", "elliptic", 100.0)]


@pytest.mark.parametrize("name", ["torques exact, updated every step", "damping of the index finger x10"])
def test_runs_that_hold_the_posture_are_repeatable(collapse, name):
    stored = next(r for r in collapse["runs"] if r["run"] == name)
    now = press(("new", name))
    assert max(stored["largest_error_deg"].values()) < 15 and now["pip_first_20deg_off_at_s"] is None
    assert now["mean_force_N"] == pytest.approx(stored["mean_force_N"], abs=0.1)


# ---- evidence ----

def test_evidence_of_the_cause_is_complete(collapse):
    new = {r["run"]: r for r in collapse["runs"] if r["variant"] == "new"}
    old = next(r for r in collapse["runs"] if r["variant"] == "reference")
    assert set(new) == set(RUNS)
    grows = [s["growth_per_s"] for s in new["as in D2"]["states"].values()]
    slow = [s["growth_per_s"] for s in old["states"].values()]
    assert min(grows) > 3 * max(slow)
    assert not any(s["numerical"] for s in new["as in D2"]["states"].values())
    for s in new["as in D2"]["states"].values():
        parts = s["parts_Nmm_per_rad"]
        assert parts["moment_arms"] < parts["contact_and_limits"] <= 0 < parts["springs"]
        assert s["weakest_stiffness_Nmm_per_rad"] < 0


def test_the_effort_weight_cuts_the_wanted_torque(collapse):
    rows = collapse["torque_wanted_and_given_at_0p9s"]
    assert len(rows) == FIRST_DRAWS
    assert all(r["largest_miss_mNm"]["0.0001"] < r["largest_miss_mNm"]["0.001"] for r in rows)
    # in two draws the DIP joint already straightens; there the muscles reach their limit with either weight
    assert sum(r["largest_miss_mNm"]["0.0001"] < 1.0 for r in rows) == 7


def test_stored_draws_repeat(study):
    raw = ROOT / "build" / "d3" / "pinch_new.npz"
    if not raw.exists():
        pytest.skip("raw runs are not in git")
    with np.load(raw) as f:
        (first, second), old = pinch_runs(("new", [0, 1])), f["runs"][:2]
    assert np.allclose(first, old[0], rtol=1e-9)
    # the finger collapses in draw 1 and multiplies the last digit of every activation: faster code for the same solver
    # (at most 4e-15 apart) moved its mean force by 0.02 N. Only the verdict and the size of the error can repeat
    assert second[4:] == tuple(old[1][4:]) and second[2] == pytest.approx(old[1][2], abs=1.0) and second[2] > 45


def test_study_uses_the_draws_of_n3_and_follows_the_rules(study):
    n3 = json.loads((ROOT / "reports" / "N3" / "v1" / "uncertainty_summary.json").read_text(encoding="utf-8"))
    assert study["uncertainty_study_sha256"] == n3["study_sha256"]
    assert study["pinch"]["reference"]["share"]["force_met"] == n3["tasks"]["pinch"]["success_criteria_met_share"]
    planned = {**RULES["pinch_runs"]["variants"], **RULES["added_after_the_first_results"]["variants"]}
    assert {v: s["runs"] for v, s in study["pinch"].items()} == {v: r["runs"] for v, r in planned.items()}
    both = {v: s["share"]["both_met"] for v, s in study["pinch"].items()}
    near = study["result"]["neighbours"]
    assert study["result"]["pinch_solved_by"] == [v for v in near if both[v] >= 0.9 and all(abs(both[v] - both[n]) <= 0.1 + 1e-9 for n in near[v])]
    assert study["result"]["timestep"] == (study["result"]["largest_change_without_contact_deg"] <= 2.0
                                           and all(t["new"]["passed"] == t["new_at_0p25ms"]["passed"] for t in study["tasks"].values()))


def test_report_numbers_match_the_evidence(collapse, study):
    text = (ROOT / "reports" / "D3" / "D3_REPORT.md").read_text(encoding="utf-8")
    label = {"reference": ("Reference model", "task"), "new": ("New values, default friction", "D2"),
             "less_creep_elliptic_10": ("New values, elliptic 10", "D2"), "less_creep_pyramidal_100": ("New values, pyramidal 100", "D2"),
             "less_creep_elliptic_100": ("New values, elliptic 100", "D2"), "less_creep_elliptic_1000": ("New values, elliptic 1000", "D2")}
    label |= {f"{v}_fast": (name, "fast") for v, (name, _) in label.items() if v != "reference"}
    for v, (name, controller) in label.items():
        s = study["pinch"][v]
        force, both = (f"{100 * s['share'][k]:.0f} %" for k in ("force_met", "both_met"))
        assert f"| {name} | {controller} | {s['runs']} | {force} | **{both}** |" in text, v
    new = next(r for r in collapse["runs"] if r["variant"] == "new" and r["run"] == "as in D2")["states"]
    old = next(r for r in collapse["runs"] if r["variant"] == "reference")["states"]
    for t, name in (("0.7 s", "0.70 s, before contact"), ("0.9 s", "0.90 s, in contact"), ("0.95 s", "0.95 s"), ("1 s", "1.00 s")):
        assert f"| {name} | {new[t]['growth_per_s']} per second | {old[t]['growth_per_s']} per second |" in text
    p = new["0.95 s"]["parts_Nmm_per_rad"]
    assert f"muscles −{-p['muscles']}, contact −{-p['contact_and_limits']}, joint springs +{p['springs']}" in text
    rows = {"None (as in D2)": "as in D2", "Exact joint torques instead of muscles, at every step": "torques exact, updated every step",
            "Exact joint torques, every 10 ms": "torques exact, updated every 10 ms", "Half the pinch force": "wanted force 0.5 N",
            "Ten times the joint damping": "damping of the index finger x10", "Friction coefficient 3 instead of 1": "friction coefficient 3"}
    for shown, run in rows.items():
        r = next(r for r in collapse["runs"] if r["variant"] == "new" and r["run"] == run)
        errors = [r["largest_error_deg"][j] for j in INDEX]
        assert f"| {shown} | " + ", ".join(f"{e:.0f}°" for e in errors) + f" | {'holds' if max(errors) <= 20 else 'collapses'} |" in text, run
    creeps = {(c["cone"], c["impratio"]): c["creep_mm_s"] for c in collapse["creep"] if c["contact"] == "measured pulp"}
    for (cone, ratio), shown in {("pyramidal", 1.0): "505", ("elliptic", 10.0): "25", ("pyramidal", 100.0): "12", ("elliptic", 100.0): "2.5",
                                 ("elliptic", 1000.0): "0.25"}.items():
        assert f"| {shown} mm/s |" in text and creeps[(cone, ratio)] == pytest.approx(float(shown), rel=0.03)
    assert f"at most {study['result']['largest_change_without_contact_deg']}° in the six tasks" in text
    euler, implicit = (max(s["largest_angle_difference_deg"] for s in collapse["step_against_implicitfast_0p125ms"]
                           if s["integrator"] == i and s["timestep_s"] == 0.0005) for i in ("Euler", "implicitfast"))
    assert f"at most {euler}° and `implicitfast` by at most {implicit}°" in text
    beats = {s["timestep_s"]: s["top_speed_rad_s"] for s in collapse["controller_of_the_task_without_contact"] if s["integrator"] == "Euler"}
    assert f"{beats[0.001]:.0f} rad/s at 1 ms, {beats[0.0005]:.0f} at 0.5 ms and {beats[0.00025]:.0f} at 0.25 ms" in text
    assert study["result"]["pinch_solved_by"] == ["less_creep_elliptic_10_fast"] and "mostly solved, not fully" in text
    strict = study["pinch"]["less_creep_elliptic_1000_fast"]["both_met_share_by_limit_deg"]
    assert (strict["15"], strict["20"], strict["25"], strict["39"]) == (0.76, 0.76, 0.92, 0.98)
    for v in ("2ms", "effort"):
        s = study["pinch"][f"less_creep_elliptic_1000_{v}"]
        assert round(s["share"]["both_met"] * s["runs"]) == {"2ms": 3, "effort": 6}[v]
    miss = sorted((r["largest_miss_mNm"]["0.001"], r["largest_miss_mNm"]["0.0001"]) for r in collapse["torque_wanted_and_given_at_0p9s"])
    assert (miss[0][0], miss[6][0]) == (0.5, 5.3) and max(m[1] for m in miss[:7]) == 0.8 and min(m[1] for m in miss[:7]) == 0.1
