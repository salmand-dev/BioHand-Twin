"""N3: the uncertainty bands vary only cited spreads, change nothing at factor one, and repeat from the seed."""

from __future__ import annotations

import copy
import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from simulation.api import model_fingerprint_exact as model_fingerprint
from simulation.myosim_source import DEFAULT_MYOSIM_DIR
from simulation.tasks import TASK_DIR, load_config, prepare_task, run_task
from simulation.uncertainty import (
    STUDY_V1,
    _stiffness_spread,
    apply_factors,
    check_targets,
    convergence,
    draw_names,
    draws,
    factors,
    load_study,
    loadings,
    own_draw,
    parameters,
    run_sample,
    shares_body_size,
)

ROOT = Path(__file__).resolve().parents[1]
SUMMARY = ROOT / "reports" / "N3" / "uncertainty_summary.json"
BANDS = ROOT / "godot_app" / "data" / "uncertainty"
needs_model = pytest.mark.skipif(not (DEFAULT_MYOSIM_DIR / "myo_sim").is_dir(), reason="third_party/myo_sim not cloned")


@pytest.fixture(scope="module")
def study():
    return load_study()


@pytest.fixture(scope="module")
def params(study):
    return parameters(study)


@pytest.fixture(scope="module")
def closing():
    cfg = load_config("hand_closing")
    return cfg, prepare_task(cfg)


def many_factors(study, params, n=20000, shape="log-normal"):
    rng = np.random.default_rng(1)
    ids = draw_names(params)
    z = rng.standard_normal((n, len(ids)))
    rows = [factors(params, dict(zip(ids, row, strict=True)), shape) for row in z]
    return {p.id: np.array([r[p.id] for r in rows]) for p in params}


@pytest.fixture(scope="module")
def drawn(study, params):
    return many_factors(study, params)


def test_every_varied_parameter_cites_a_source_with_a_spread(params):
    for p in params:
        src = yaml.safe_load((ROOT / p.source_file).read_text(encoding="utf-8"))
        assert "doi" in json.dumps(src, default=str)
        assert 0 < p.cv < 1 and 0 < p.own_cv <= p.cv + 1e-9 and p.published


def test_joints_without_a_measured_spread_are_refused(study):
    rows = yaml.safe_load((ROOT / "data/sources/passive_joint_stiffness.yaml").read_text(encoding="utf-8"))["joints"]
    varied = {*study["parameters"]["joint_stiffness"]["joints"], "mcp2_flexion_r"}    # version 2 takes the index from the finger data
    for joint, row in rows.items():
        if joint in varied:
            _stiffness_spread(row)
        else:                               # assumed (thumb) or estimated by analogy (MCP 3-5)
            with pytest.raises(ValueError):
                _stiffness_spread(row)


def test_transcribed_pcsa_agrees_with_its_printed_fraction():
    src = yaml.safe_load((ROOT / "data/sources/holzbaur2007_muscle_pcsa.yaml").read_text(encoding="utf-8"))
    total = 219.9                           # cm2, the sum of the 32 printed means
    for key, row in src["muscles"].items():
        assert abs(100 * row["pcsa_cm2"][0] / total - row["pcsa_fraction_percent"][0]) < 0.35, key


def test_factors_keep_the_mean_and_the_published_spread(params, drawn):
    f = drawn
    for p in params:
        assert np.mean(f[p.id]) == pytest.approx(1.0, abs=0.02), p.id
        # a muscle whose fraction varies as much as its PCSA has no shared part; the spread is then its own
        expected = np.sqrt(np.expm1(sum(x * x for x in loadings(p))))
        assert expected == pytest.approx(p.cv, rel=1e-6)
        assert np.std(f[p.id]) == pytest.approx(p.cv, rel=0.06), p.id
        assert np.min(f[p.id]) > 0


def test_muscles_scale_together_and_stiffness_does_not(params, drawn):
    f = drawn
    assert np.corrcoef(np.log(f["force_FDS"]), np.log(f["force_FDP"]))[0, 1] > 0.8
    assert abs(np.corrcoef(np.log(f["stiffness_flexion_r"]), np.log(f["force_FDP"]))[0, 1]) < 0.03
    assert abs(np.corrcoef(np.log(f["specific_tension_added_muscles"]), np.log(f["force_FPL"]))[0, 1]) < 0.03
    assert [p.id for p in params if not shares_body_size(p) and not p.pattern] == [
        "stiffness_flexion_r", "stiffness_deviation_r", "stiffness_pro_sup_r", "specific_tension_added_muscles"]


def test_fingers_vary_together_as_the_measured_people_do(params, drawn):
    f, by_id = drawn, {p.id: p for p in params}
    rows = yaml.safe_load((ROOT / "data/sources/finger_passive_dynamics.yaml").read_text(encoding="utf-8"))["joints"]
    assert len([p for p in params if p.pattern]) == 2 * len(rows) == 32
    for a, b in (("stiffness_mcp2_flexion_r", "damping_mcp2_flexion_r"), ("stiffness_mcp2_flexion_r", "stiffness_pm2_flexion_r"),
                 ("damping_md2_flexion_r", "damping_pm4_flexion_r")):            # joints without a gap in the tables
        key = {"stiffness": "values_Nm_per_rad", "damping": "damping_Nms_per_rad"}
        x, y = (np.log(rows[i.split("_", 1)[1]][key[i.split("_")[0]]]) for i in (a, b))
        measured = np.corrcoef(x, y)[0, 1]
        assert np.dot(by_id[a].pattern, by_id[b].pattern) == pytest.approx(measured, abs=1e-9)
        assert np.corrcoef(np.log(f[a]), np.log(f[b]))[0, 1] == pytest.approx(measured, abs=0.03)
    assert abs(np.corrcoef(np.log(f["stiffness_mcp2_flexion_r"]), np.log(f["force_FDP"]))[0, 1]) < 0.03


def test_a_gap_in_the_tables_counts_as_the_mean(params):
    rows = yaml.safe_load((ROOT / "data/sources/finger_passive_dynamics.yaml").read_text(encoding="utf-8"))["joints"]
    for p in params:
        if p.pattern:
            gaps = [v is None for v in rows[p.targets[0]]["values_Nm_per_rad"]]
            assert [c == 0.0 for c in p.pattern] == gaps and np.sum(np.square(p.pattern)) == pytest.approx(1.0)


def test_version_1_still_gives_the_draws_that_d1_to_d3_used():
    study = load_study(STUDY_V1)
    params = parameters(study)
    z = np.random.default_rng([20261225, 3]).standard_normal(23)
    d = draws(study, params, 3)
    assert list(d) == ["body_size", *[p.id for p in params]] and list(d.values()) == z.tolist()
    assert all(own_draw(p, d) == d[p.id] for p in params)


def test_normal_shape_has_the_same_spread(study, params):
    f = many_factors(study, params, shape="normal")
    for p in params:
        assert np.std(f[p.id]) == pytest.approx(p.cv, rel=0.08), p.id


@needs_model
def test_factor_one_changes_nothing(study, params, closing):
    cfg, prep = closing
    check_targets(prep.model, params)
    before = model_fingerprint(prep.model)
    plain = run_task(cfg)
    _, names, s = run_sample(cfg, prep, params, {p.id: 1.0 for p in params}, study)
    cols = [plain.columns.index(f"q_{n}_rad") for n in names]
    assert np.array_equal(plain.rows[:, cols], s.q)
    assert model_fingerprint(prep.model) == before


@needs_model
def test_factors_change_only_their_targets(params, closing):
    _, prep = closing
    for p in params:
        m = copy.copy(prep.model)
        apply_factors(m, params, {q.id: (1.5 if q.id == p.id else 1.0) for q in params})
        force = {m.actuator(a).name for a in range(m.nu)
                 if m.actuator_gainprm[a, 2] != prep.model.actuator_gainprm[a, 2]}
        stiff = {m.joint(j).name for j in range(m.njnt)
                 if np.any(m.jnt_stiffness[j] != prep.model.jnt_stiffness[j])}
        damped = {m.joint(j).name for j in range(m.njnt)
                  if m.dof_damping[m.jnt_dofadr[j]] != prep.model.dof_damping[m.jnt_dofadr[j]]}
        assert {"peak_force": force, "joint_stiffness": stiff, "joint_damping": damped}[p.kind] == set(p.targets)
        assert len(force | stiff | damped) == len(p.targets)
        for name in damped:
            dof = m.joint(name).dofadr[0]
            assert m.dof_damping[dof] == pytest.approx(1.5 * prep.model.dof_damping[dof])
        for name in force:
            a = m.actuator(name).id
            assert m.actuator_gainprm[a, 2] == pytest.approx(1.5 * prep.model.actuator_gainprm[a, 2])
            assert m.actuator_biasprm[a, 2] == pytest.approx(1.5 * prep.model.actuator_biasprm[a, 2])


@needs_model
def test_a_run_repeats_from_the_seed_and_does_not_depend_on_the_others(study, params, closing):
    cfg, prep = closing
    a = [run_sample(cfg, prep, params, factors(params, draws(study, params, i)), study)[2].q for i in (3, 7)]
    b = run_sample(cfg, prepare_task(cfg), params, factors(params, draws(study, params, 7)), study)[2].q
    assert np.array_equal(a[1], b) and not np.array_equal(a[0], a[1])


def test_convergence_check_can_fail():
    rng = np.random.default_rng(0)
    q = rng.normal(0, 0.1, (400, 5, 1))
    assert convergence(q, [5, 95], 1.0, 0.1)["ok"].all()
    q[:200] *= 3                            # first half much wider than the whole
    assert not convergence(q, [5, 95], 1.0, 0.1)["ok"].any()


# ---------------- the published results ----------------
@pytest.fixture(scope="module")
def summary():
    return json.loads(SUMMARY.read_text(encoding="utf-8"))


def test_results_belong_to_the_current_rules_and_cover_every_task(study, params, summary):
    assert summary["study_sha256"] == study["sha256"]
    assert set(summary["tasks"]) == {p.stem for p in TASK_DIR.glob("*.yaml")}
    assert set(summary["parameters"]) == {p.id for p in params}
    assert summary["fixed"] == study["fixed"]


def test_only_converged_bands_are_published(study, summary):
    for task, row in summary["tasks"].items():
        band = json.loads((BANDS / f"{task}.json").read_text(encoding="utf-8"))
        assert band["fingerprint_sha256"] == row["fingerprint_sha256"]
        assert row["failed_runs"] <= study["checks"]["failed_share_limit"] * row["runs"] or not band["joints"]
        assert set(band["joints"]).isdisjoint(row["joints_without_converged_band"])
        for joint in band["joints"].values():
            lo, mid, hi = (np.array(joint[k]) for k in ("p5", "p50", "p95"))
            assert len(lo) == len(band["time_s"]) and (lo <= mid).all() and (mid <= hi).all()


@needs_model
@pytest.mark.parametrize("task", ["hand_closing", "wrist_flexion_extension"])
def test_recorded_runs_repeat_with_the_current_model(study, params, summary, task):
    """Repeats two recorded runs. Fails if the model, a source value or the drawing rule changed since the study."""
    cfg = load_config(task)
    prep = prepare_task(cfg)
    for i, recorded in summary["tasks"][task]["final_angles_deg_of_runs"].items():
        q = run_sample(cfg, prep, params, factors(params, draws(study, params, int(i))), study)[2].q
        assert np.degrees(q[-1]) == pytest.approx(np.array(recorded), abs=0.1)


def test_report_numbers_match_the_evidence(summary):
    text = (ROOT / "reports" / "N3" / "N3_REPORT.md").read_text(encoding="utf-8")
    tasks = summary["tasks"]
    joints = [v for t in tasks.values() for v in t["joints"].values()]
    withheld = sum(len(t["joints_without_converged_band"]) for t in tasks.values())
    assert f"{len(joints) - withheld} of {len(joints)} joint bands pass" in text
    wide = [(v["drivers_at_largest_width"] or [{"draw": ""}])[0]["draw"] for v in joints if v["largest_width_deg"] >= 10]
    assert f"{wide.count('body_size')} of the {len(wide)} joint bands that reach 10°" in text
    assert sum(t["failed_runs"] for t in tasks.values()) == 0 and "0 of 3200" in text
    shape = max(v.get("other_shape_change_deg", 0) for v in joints)
    assert f"move by up to {shape:.0f}°" in text
    pinch = tasks["pinch"]
    rows = pinch["follow_up"]["missed_by_index_mcp_stiffness"]
    assert "| Missed, of 80 runs each | **" + f"{rows[0]['missed']}** | " + " | ".join(str(r["missed"]) for r in rows[1:]) + " |" in text
    assert f"**{pinch['success_criteria_met_share']:.0%}**".replace("%", " %") in text
    missed = pinch["follow_up"]["runs_that_missed"]
    assert f"In the {missed['count']} runs that missed" in text and f"Contact was lost in {missed['with_contact_lost']} of them" in text
