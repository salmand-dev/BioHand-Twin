"""D5: the target of the pinch moves gradually instead of jumping."""

from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from d5_pinch_start import course_error, pinch, varied

from simulation.api import BioHandSession
from simulation.myosim_source import DEFAULT_MYOSIM_DIR
from simulation.tasks import (
    PoseTracker,
    build_task_model,
    config_sha256,
    load_config,
    load_config_d4,
    run_task,
    target_share,
)

RULES_FILE = ROOT / "data" / "experiments" / "pinch_start_v1.yaml"
RULES = yaml.safe_load(RULES_FILE.read_text(encoding="utf-8"))
SOURCE = yaml.safe_load((ROOT / "data" / "sources" / "finger_grasp_trajectory.yaml").read_text(encoding="utf-8"))
RESULT = json.loads((ROOT / "reports" / "D5" / "pinch_start.json").read_text(encoding="utf-8"))
REPORT = (ROOT / "reports" / "D5" / "D5_REPORT.md").read_text(encoding="utf-8")
needs_model = pytest.mark.skipif(not (DEFAULT_MYOSIM_DIR / "myo_sim").is_dir(), reason="third_party/myo_sim not cloned")


@pytest.fixture(scope="module")
def run():
    cfg = load_config("pinch")
    return cfg, run_task(cfg)


# ---- the curve ----

def test_curve_is_the_cited_equation():
    c, x = SOURCE["equation"]["coefficients"], np.linspace(0, 1, 11)
    assert np.allclose(target_share(0.5 * x, 0.5), c["x5"] * x**5 + c["x4"] * x**4 + c["x3"] * x**3, atol=1e-14)


def test_curve_starts_and_ends_at_rest():
    e = 1e-4
    assert target_share(0.0, 0.5) == 0 and target_share(0.5, 0.5) == 1 and target_share(9.0, 0.5) == 1
    for t in (0.0, 0.5):                                         # speed and acceleration are zero on both sides
        a, b, c = (float(target_share(t + k * e, 0.5)) for k in (-1, 0, 1))
        assert abs(c - a) / (2 * e) < 1e-3 and abs(a - 2 * b + c) / e**2 < 0.1
    assert np.all(np.diff(target_share(np.linspace(0, 0.5, 200), 0.5)) > 0)


def test_without_an_arrival_time_the_target_is_there_at_once():
    assert np.array_equal(target_share(np.array([0.0, 0.1, 2.0]), 0.0), np.ones(3))


@needs_model
def test_controller_follows_the_curve_and_is_otherwise_the_same():
    """Same state, same torque demand once the target has arrived; before, the pull grows with the curve."""
    import mujoco
    old, new = load_config_d4("pinch"), pinch(0.5)
    model, _ = build_task_model(old)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    def activation(cfg, t):
        data.time = t
        return PoseTracker(model, cfg["policy"], cfg).control(data).copy()

    assert np.array_equal(activation(old, 0.0), activation(old, 0.4)) and not np.array_equal(activation(new, 0.0), activation(old, 0.0))
    assert np.array_equal(activation(new, 0.5), activation(old, 0.5))
    pull = [np.abs(activation(new, t) - activation(new, 0.0)).sum() for t in (0.1, 0.25, 0.4)]
    assert 0 < pull[0] < pull[1] < pull[2]


# ---- the task ----

def test_the_task_is_the_pinch_of_d4_with_the_chosen_arrival_time():
    now, d4 = load_config("pinch"), load_config_d4("pinch")
    assert now["policy"] == {**d4["policy"], "target_reached_at_s": RESULT["chosen_s"]}
    assert {k for k in now if now[k] != d4.get(k)} == {"policy", "metrics"} and now["success"] == d4["success"]
    assert [m for m in now["metrics"] if m not in d4["metrics"]] == [{"kind": "largest_course_error", "name": "course_error"}]
    assert load_config_d4("hand_closing") == load_config("hand_closing")


@needs_model
def test_the_finger_no_longer_shoots_past_its_target(run):
    """The jerk of D4: all three index joints reached their limits. Rule 2 of the study, on the recorded task."""
    cfg, r = run
    error, _, _ = course_error(r, cfg)
    assert np.radians(error) <= RULES["course_limit_rad"] and r.success["all_passed"]
    assert r.metrics["course_error"] == pytest.approx(np.radians(error), abs=1e-4)
    for j in ("mcp2_flexion_r", "pm2_flexion_r", "md2_flexion_r"):
        assert np.degrees(r.column(f"q_{j}_rad").max()) < 88, j                 # the joint limits are at 90; it still goes 14 too far
    old = run_task(load_config_d4("pinch"))
    assert old.column("q_mcp2_flexion_r_rad").max() > np.radians(85)            # so that this test can fail


@needs_model
def test_a_run_and_its_band_name_the_same_task_settings():
    """The two pinches share the model fingerprint, so only this keeps the viewer from mixing them."""
    session = BioHandSession(task_id="pinch")
    band = json.loads((ROOT / "godot_app" / "data" / "uncertainty" / "pinch.json").read_text(encoding="utf-8"))
    assert session.metadata()["simulation"]["task"]["sha256"] == band["task_sha256"] == config_sha256(load_config("pinch"))
    assert config_sha256(load_config_d4("pinch")) != band["task_sha256"] and session.fingerprint == band["fingerprint_sha256"]


# ---- the evidence ----

def test_results_belong_to_the_rules_and_the_rules_chose_the_time():
    text = RULES_FILE.read_bytes().replace(b"\r\n", b"\n")
    assert RESULT["rules_sha256"] == hashlib.sha256(text).hexdigest()
    rows = RESULT["candidates"]
    assert [r["target_reached_at_s"] for r in rows] == RULES["candidates_s"]
    assert RESULT["chosen_s"] == next(r["target_reached_at_s"] for r in rows if all(r["rules"].values()))
    for r in rows:
        assert r["rules"]["2_course"] == (np.radians(r["course_error_deg"]) <= RULES["course_limit_rad"])
        assert r["rules"]["4_varied"] == (r["varied"]["met"] >= RESULT["pinch_of_d4"]["varied"]["met"])


@needs_model
def test_recorded_run_and_two_draws_repeat(run):
    cfg, r = run
    row = next(x for x in RESULT["candidates"] if x["target_reached_at_s"] == RESULT["chosen_s"])
    assert course_error(r, cfg)[0] == pytest.approx(row["course_error_deg"], abs=0.1)
    assert r.metrics["pinch_force_mean_last_0p5s"] == pytest.approx(row["mean_force_N"], abs=0.01)
    met = [v[0] for v in varied((RESULT["chosen_s"], [0, 1]))]
    assert met == [1.0, 1.0]


def test_all_400_draws_are_the_ones_behind_the_bands():
    old, new = RESULT["all_draws"]["pinch_of_d4"], RESULT["all_draws"]["adopted"]
    now = json.loads((ROOT / "reports" / "N3" / "uncertainty_summary.json").read_text(encoding="utf-8"))["tasks"]["pinch"]
    before = json.loads((ROOT / "reports" / "D4" / "pinch_bands_d4.json").read_text(encoding="utf-8"))["pinch"]
    for row, summary in ((new, now), (old, before)):
        assert row["runs"] == 400 and row["met"] / 400 == pytest.approx(summary["success_criteria_met_share"], abs=1e-4)
    for key, digits in (("met", "| **Of 400 varied runs:** pass"), ("an_index_joint_beyond_88_deg", "| An index joint goes beyond 88°"),
                        ("met_and_course_kept", "| Pass and stay within 20° of the moving target")):
        assert f"{digits} | {old[key]} | {new[key]} |" in REPORT


def test_report_numbers_match_the_evidence():
    for r in [RESULT["pinch_of_d4"], *RESULT["candidates"]]:
        assert f"{r['varied']['met']} of {r['varied']['runs']}" in REPORT and f"{r['course_error_deg']:.0f}°" in REPORT
    old, new = RESULT["pinch_of_d4"], RESULT["candidates"][0]
    assert f"| {old['index_highest_speed_deg_per_s']}°/s | {new['index_highest_speed_deg_per_s']}°/s |" in REPORT
    assert f"| {1e3 * old['max_kinetic_energy_J']:.1f} mJ | {1e3 * new['max_kinetic_energy_J']:.1f} mJ |" in REPORT
