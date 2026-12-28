"""D2: measured stiffness and damping of every finger joint, and measured fingertip contact (patch finger_dynamics_v2)."""

from __future__ import annotations

import copy
import json
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from d2_derive_finger_dynamics import joint_inertia, oscillation
from d2_finger_dynamics import BASE, PATCH, RUNS, VARIANTS, prepared, run_key, simulate, use_kamper
from d2_pinch_control import SCALES, SPEED_LIMIT, policy

from simulation.contact import apply_pulp_contact, contact_force, pulp_force, two_pulps
from simulation.kinematics import FINGERTIP_SITES
from simulation.myosim_source import DEFAULT_MYOSIM_DIR, build_myohand
from simulation.patches import Patch, PatchError, build_biohand_model
from simulation.tasks import PoseTracker, load_config_v1

SOURCE = yaml.safe_load((ROOT / "data" / "sources" / "finger_passive_dynamics.yaml").read_text(encoding="utf-8"))
JOINTS = list(SOURCE["joints"])
needs_model = pytest.mark.skipif(not (DEFAULT_MYOSIM_DIR / "myo_sim").is_dir(), reason="third_party/myo_sim not cloned")


def series(joint: str, key: str) -> np.ndarray:
    return np.array([np.nan if v is None else v for v in SOURCE["joints"][joint][key]], dtype=float)


@pytest.fixture(scope="module")
def upstream():
    return build_myohand("fragment")


@pytest.fixture(scope="module")
def models():
    return build_biohand_model(BASE).model, build_biohand_model((*BASE, PATCH)).model


def test_source_covers_four_joints_of_four_fingers_in_23_people():
    assert len(JOINTS) == 16
    for joint in JOINTS:
        k, b = series(joint, "values_Nm_per_rad"), series(joint, "damping_Nms_per_rad")
        assert len(k) == len(b) == len(SOURCE["joints"][joint]["source_inertia_kgm2"]) == 23
        assert np.array_equal(np.isnan(k), np.isnan(b)) and np.isfinite(k).sum() >= 20
        assert np.nanmin(k) > 0 and np.nanmin(b) > 0


def test_index_means_equal_the_articles_own_tables():
    # Tables 6 and 7 of the article: PIP 0.0144 (0.0064), MCP 0.0366 (0.0127)
    for joint, mean, sd in (("pm2_flexion_r", 0.0144, 0.0064), ("mcp2_flexion_r", 0.0366, 0.0127)):
        k = series(joint, "values_Nm_per_rad")
        assert np.nanmean(k) == pytest.approx(mean, abs=5e-5) and np.nanstd(k, ddof=1) == pytest.approx(sd, abs=5e-5)


@pytest.mark.parametrize(("column", "printed"), [("mcp{}_flexion_r", (0.562, 0.614, 0.591, 0.689)), ("pm{}_flexion_r", (0.665, 0.688, 0.673, 0.625)),
                                                 ("md{}_flexion_r", (0.687, 0.681, 0.655, 0.652)), ("mcp{}_abduction_r", (0.574, 0.63, 0.584, 0.649))])
def test_damping_ratios_equal_the_articles_table_5(column, printed):
    """Stiffness, damping and inertia of every person must give the damping ratio the article prints."""
    for digit, want in zip((2, 3, 4, 5), printed, strict=True):
        j = column.format(digit)
        ratio = series(j, "damping_Nms_per_rad") / (2 * np.sqrt(series(j, "values_Nm_per_rad") * series(j, "source_inertia_kgm2")))
        assert np.nanmean(ratio) == pytest.approx(want, abs=0.0025)


def test_measured_stiffness_agrees_with_slow_measurements_and_kamper_does_not():
    for row in SOURCE["cross_check_Nm_per_rad"]:
        mean = np.nanmean(series(row["joint"], "values_Nm_per_rad"))
        k = SOURCE["kamper2001_index"]["mcp" if "mcp" in row["joint"] else "pip"]
        assert 0.5 < mean / row["value"] < 1.5
        assert (k["a"] * k["neutral_rad"] ** 2 + k["b"] * k["neutral_rad"] + k["c"]) / row["value"] > 9


@needs_model
def test_patch_changes_only_what_the_rules_name(models):
    old, new = models
    for j in range(old.njnt):
        d, name = old.jnt_dofadr[j], old.joint(j).name
        for field in ("dof_damping", "dof_armature"):
            assert (getattr(old, field)[d] != getattr(new, field)[d]) == (name in JOINTS), (field, name)
        for field in ("jnt_stiffness", "jnt_solref", "jnt_solimp"):
            assert name in JOINTS or np.array_equal(getattr(old, field)[j], getattr(new, field)[j]), (field, name)
    for field in ("jnt_range", "actuator_gainprm", "actuator_lengthrange", "body_pos", "site_pos", "qpos_spring", "geom_solref"):
        assert np.array_equal(getattr(old, field), getattr(new, field)), field
    assert (old.opt.timestep, new.opt.timestep) == (0.002, 0.001)
    v1 = build_biohand_model((*BASE, "finger_dynamics_v1")).model
    assert np.array_equal(v1.body_inertia, new.body_inertia) and np.array_equal(v1.body_ipos, new.body_ipos)


@needs_model
def test_built_model_has_the_measured_values(models):
    new = models[1]
    rows = {c["joint"]: c for c in Patch.load(PATCH).data["changes"] if c["field"] == "joint_stiffness"}
    for joint in JOINTS:
        j = new.joint(joint)
        assert new.dof_damping[j.dofadr[0]] == pytest.approx(np.nanmean(series(joint, "damping_Nms_per_rad")), rel=1e-4)
        total = np.nanmean(series(joint, "values_Nm_per_rad"))
        assert new.jnt_stiffness[j.id] == pytest.approx(max(0.0, total - max(0.0, rows[joint]["model_muscle_k_Nm_per_rad"])), abs=1e-5)


@needs_model
@pytest.mark.parametrize(("field", "key", "value", "message"), [
    ("joint_stiffness", "stiffness_Nm_per_rad", 0.4, "must lie in"), ("joint_stiffness", "target_total_Nm_per_rad", 0.05, "!= source"),
    ("joint_damping", "damping_Nms_per_rad", 0.0142, "differs from the source"), ("joint_damping", "evidence", "assumed", "differs from the source"),
    ("joint_armature", "armature_kgm2", 1e-3, "numerical setting"), ("joint_armature", "evidence", "measured", "numerical setting"),
    ("joint_armature", "upstream_value_kgm2", 1e-5, "re-audit"), ("timestep", "patched_value_s", 0.004, "numerical setting"),
    ("joint_limit_softness", "solimp", [0.5, 0.9, 0.001, 0.5, 2.0], "only become stiffer"),
    ("joint_limit_softness", "evidence", "measured", "only become stiffer")])
def test_patch_refuses_other_values(upstream, field, key, value, message):
    p = Patch.load(PATCH)
    bad = Patch(p.patch_id, copy.deepcopy(p.data)) if hasattr(p, "patch_id") else copy.deepcopy(p)
    next(c for c in bad.data["changes"] if c["field"] == field)[key] = value
    with pytest.raises(PatchError, match=message):
        bad.validate(upstream.model, upstream.spec)


@needs_model
def test_fingers_swing_as_fast_as_measured(models):
    """The inertias come from another source than the stiffness, so this is a check and not a repetition of the input."""
    checks = json.loads((ROOT / "reports" / "D2" / "source_checks.json").read_text(encoding="utf-8"))["joints"]
    outside = {j for j, r in checks.items() if not r["measured_hz_mean_min_max"][1] <= r["model_new_hz"] <= r["measured_hz_mean_min_max"][2]}
    assert outside == {"mcp2_flexion_r", "mcp3_flexion_r", "mcp4_flexion_r", "mcp5_flexion_r", "pm5_flexion_r"}   # as the report says
    assert all(checks[j]["model_new_hz"] > 0.8 * checks[j]["measured_hz_mean_min_max"][1] for j in outside)
    assert all(r["model_old_hz"] < r["measured_hz_mean_min_max"][1] for r in checks.values())
    new = models[1]
    j = new.joint("pm2_flexion_r")
    hz, ratio = oscillation(float(new.jnt_stiffness[j.id]), float(new.dof_damping[j.dofadr[0]]), joint_inertia(new, "pm2_flexion_r") + 1e-6)
    assert hz == pytest.approx(checks["pm2_flexion_r"]["model_new_hz"], abs=0.01)
    assert ratio == pytest.approx(checks["pm2_flexion_r"]["model_new_ratio"], abs=0.01)


def test_oscillation_of_a_known_system():
    hz, ratio = oscillation(k=(2 * np.pi * 5) ** 2 * 0.01, b=2 * 0.3 * 0.01 * 2 * np.pi * 5, i=0.01)
    assert hz == pytest.approx(5.0) and ratio == pytest.approx(0.3)


def test_pulp_law_has_the_published_form():
    # T(x) = b/m (exp(m x) - 1), slope m T + b, times c0 = 0.82 (held force): m 2.48 per mm, b 0.25 N/mm
    assert float(pulp_force(1e-3)) == pytest.approx(0.82 * 0.25 / 2.48 * (np.exp(2.48) - 1))
    slope = (float(pulp_force(1e-3 + 1e-8)) - float(pulp_force(1e-3 - 1e-8))) / 2e-8
    assert slope == pytest.approx(2480 * float(pulp_force(1e-3)) + 0.82 * 250, rel=1e-5)


def test_fitted_contact_follows_the_measured_curve():
    c = two_pulps()
    r = np.linspace(0.3, 1.0, 30) * c.solimp[2]
    assert np.allclose(contact_force(r, c), pulp_force(r / 2), rtol=0.09)


SPHERE = """<mujoco><option timestep="0.001" gravity="0 0 0"/><worldbody><geom name="p" type="plane" size="1 1 1"/>
<body pos="0 0 .01"><joint type="slide" axis="0 0 1"/><geom name="s" type="sphere" size=".01" mass="{mass}"/></body></worldbody>
<contact><pair geom1="p" geom2="s" solref="{solref}"/></contact></mujoco>"""


def penetration(mass: float, force: float, pulp: bool, solref: str = "0.02 1") -> float:
    m = mujoco.MjModel.from_xml_string(SPHERE.format(mass=mass, solref=solref))
    if pulp:
        apply_pulp_contact(m)
    d = mujoco.MjData(m)
    d.qfrc_applied[0] = -force
    mujoco.mj_step(m, d, 2000)
    return float(-d.qpos[0])


@pytest.mark.parametrize("force", [0.5, 1.0, 2.0])
def test_simulated_contact_gives_the_measured_compression_for_any_mass(force):
    light, heavy = penetration(0.002, force, True), penetration(0.02, force, True)
    assert light == pytest.approx(heavy, rel=1e-3)
    assert float(pulp_force(light / 2)) == pytest.approx(force, rel=0.09)


def test_mujocos_direct_contact_settings_still_depend_on_mass():
    """Corrects D1, which called these settings a stiffness in N/m that does not depend on the finger's mass."""
    assert penetration(0.002, 1.0, False, "-20000 -200") > 4 * penetration(0.02, 1.0, False, "-20000 -200")


@needs_model
def test_kamper_variant_uses_the_reports_numbers():
    m = build_biohand_model((*BASE, PATCH)).model
    use_kamper(m)
    for joint, damping, k in (("mcp3_flexion_r", 0.0142, 0.3823), ("pm3_flexion_r", 0.0105, 0.3426), ("md3_flexion_r", 0.0081, 0.133)):
        j = m.joint(joint)
        assert m.dof_damping[j.dofadr[0]] == damping and m.jnt_stiffness[j.id] == pytest.approx(k, abs=1e-4)


@needs_model
def test_variants_differ_as_named():
    old, new = prepared("pinch", "old")[1].model, prepared("pinch", "new")[1].model
    pulp, joints = prepared("pinch", "pulp")[1].model, prepared("pinch", "joints")[1].model
    assert np.array_equal(pulp.dof_damping, old.dof_damping) and np.array_equal(joints.dof_damping, new.dof_damping)
    assert np.array_equal(joints.pair_solref, old.pair_solref) and (new.pair_solref[:, 0] < 0).all() and (pulp.pair_solref[:, 0] < 0).all()


@pytest.fixture(scope="module")
def evidence():
    return json.loads((ROOT / "reports" / "D2" / "finger_dynamics.json").read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def control():
    return json.loads((ROOT / "reports" / "D2" / "pinch_control.json").read_text(encoding="utf-8"))


@needs_model
def test_relaxed_fingers_hang_and_do_not_fold():
    """The first version of the patch let the little finger fold to 82 deg at rest while rest_neutral passed."""
    r = simulate(("rest_neutral", "new", None, None))
    assert r["passed"] and r["healthy"]
    final = {j: float(np.degrees(r["q"][-1, r["joints"].index(j)])) for j in JOINTS if "flexion" in j}
    assert 0 < min(final.values()) and max(final.values()) < 25


def test_joints_stay_at_their_limits(evidence):
    """MuJoCo's limits get softer with the inertia; without the stiffer setting joints went 22 deg beyond them.

    hand_closing: 4 deg in one sample while the finger hits its limit. pinch: the old controller makes the finger beat.
    """
    allowed = {"hand_closing": 4.0, "pinch": 20.0}
    for task, r in evidence["tasks"].items():
        assert r["new"]["over_limit"]["deg"] < allowed.get(task, 1.5), task


@needs_model
def test_stored_runs_are_told_apart_by_springs_and_contact():
    m = prepared("pinch", "new")[1].model
    key, spring, contact = run_key("x", m), copy.deepcopy(m), copy.deepcopy(m)
    spring.jnt_stiffness[spring.joint("pm2_flexion_r").id] *= 1.01
    contact.pair_solref[0, 0] *= 1.01
    assert len({key, run_key("x", spring), run_key("x", contact)}) == 3


@needs_model
def test_pinch_torques_pull_the_fingertips_together():
    """The torques must equal the change of the fingertip distance with each joint (virtual work)."""
    cfg, prep = prepared("pinch", "new")
    m = prep.model
    d, q0 = mujoco.MjData(m), np.random.default_rng(0).uniform(0.05, 0.3, m.nq)
    tips = [m.site(FINGERTIP_SITES[k]).id for k in ("thumb", "index")]

    def distance(q: np.ndarray) -> float:
        d.qpos[:] = q
        mujoco.mj_forward(m, d)
        return float(np.linalg.norm(d.site_xpos[tips[0]] - d.site_xpos[tips[1]]))
    tracker = PoseTracker(m, {**cfg["policy"], **policy()}, cfg)
    distance(q0)
    torque = tracker._press_together(d).copy()
    slope = [(distance(q0 + 1e-6 * e) - distance(q0 - 1e-6 * e)) / 2e-6 for e in np.eye(m.nq)]
    assert np.allclose(torque, -np.array(slope), atol=1e-6) and np.abs(torque).max() > 0.01


def test_new_controller_differs_from_the_task_of_that_time_and_its_gains_follow_the_rule(control):
    task, new = load_config_v1("pinch")["policy"], policy()
    assert not {"compensate", "pinch_force_N"} & set(task)
    assert new["target_angles_rad"] == task["target_angles_rad"]
    steady = [r["scale"] for r in control["gain_choice_without_contact"]
              if r["model"] == "new" and r["compensate"] == "spring" and r["top_speed_rad_s"] < SPEED_LIMIT]
    assert len([r for r in control["gain_choice_without_contact"] if r["compensate"] == "spring"]) == len(SCALES)
    assert max(steady) == control["largest_steady_scale"]
    assert new["kp_Nm_per_rad"] == pytest.approx(task["kp_Nm_per_rad"] * max(steady))
    assert new["kd_Nms_per_rad"] == pytest.approx(task["kd_Nms_per_rad"] * max(steady))


def test_evidence_uses_the_draws_of_n3_and_follows_the_rules(evidence):
    n3 = json.loads((ROOT / "reports" / "N3" / "v1" / "uncertainty_summary.json").read_text(encoding="utf-8"))
    assert evidence["uncertainty_study_sha256"] == n3["study_sha256"]
    assert evidence["pinch"]["old"]["criteria_met_share"] == n3["tasks"]["pinch"]["success_criteria_met_share"]
    assert {v: evidence["pinch"][v]["runs"] for v in VARIANTS} == RUNS
    r = evidence["result"]
    assert r["recommended"] == (r["1_healthy"] and r["2_timestep"] and not r["4_tasks_that_no_longer_pass"])


def test_report_numbers_match_the_evidence(evidence, control):
    text = (ROOT / "reports" / "D2" / "D2_REPORT.md").read_text(encoding="utf-8")
    label = {"old": "Reference model", "new": "New values and measured fingertip", "joints": "New joints only",
             "pulp": "Measured fingertip only", "kamper": "Kamper and Rymer's values and measured fingertip"}
    for v, name in label.items():
        r = evidence["pinch"][v]
        share = f"{r['criteria_met_share']:.0%}".replace("%", " %")
        assert f"| {name} | {r['runs']} | {share} | {r['mean_force_N_p5_p50_p95'][1]:.2f} N |" in text.replace("**", ""), v
    new = control["pinch_400_runs"]
    assert f"| Force criterion met | **{new['criteria_met_share']:.0%}** |".replace("%", " %") in text
    assert f"| {new['contact_lost']} runs |" in text and " / ".join(f"{x:.2f}" for x in new["mean_force_N_p5_p50_p95"]) + " N" in text
    assert f"| **{new['index_pip_ends_straight']} runs** |" in text and f"| **{new['criteria_met_and_not_straight']} runs** |" in text
    for joint, key in (("Hand closing, time to half of the final angle: index MCP", "mcp2_flexion_r"), ("index PIP", "pm2_flexion_r"), ("index DIP", "md2_flexion_r")):
        assert f"| {joint} | " + " | ".join(f"{evidence['hand_closing'][v][key]['half_way_s']:.3f} s" for v in ("old", "new")) + " |" in text
    closing = evidence["tasks"]["hand_closing"]
    assert f"{closing['new_at_0p5ms']['largest_angle_change_deg']}° in `hand_closing`" in text
    assert max(r["0p5ms_against_0p25ms"]["largest_angle_change_deg"] for r in evidence["tasks"].values() if "0p5ms_against_0p25ms" in r) <= 0.52
    assert not evidence["result"]["recommended"] and evidence["result"]["4_tasks_that_no_longer_pass"] == ["pinch"]
    beat = next(r for r in control["gain_choice_without_contact"] if r["model"] == "new" and r["compensate"] == "passive")
    assert f"up to {beat['top_speed_rad_s']:.0f} rad/s" in text
