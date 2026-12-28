"""The reference model since 2026-12-26: finger values of D2, step of 0.5 ms and the pinch that was tested in D3."""

from __future__ import annotations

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

from d3_pinch_study import prepared

from biomechanics.frames import (
    mujoco_to_godot_points,
    mujoco_to_godot_pos,
    mujoco_to_godot_quat,
    mujoco_to_godot_quats,
)
from simulation.api import model_fingerprint
from simulation.contact import two_pulps
from simulation.myosim_source import DEFAULT_MYOSIM_DIR
from simulation.patches import DEFAULT_PATCHES, REFERENCE_V1, build_biohand_model
from simulation.static_opt import solve_activations
from simulation.tasks import TASK_DIR, build_task_model, load_config, load_config_d4, load_config_v1

RULES = yaml.safe_load((ROOT / "data" / "experiments" / "reference_model_v2.yaml").read_text(encoding="utf-8"))
FINGERS = yaml.safe_load((ROOT / "data" / "sources" / "finger_passive_dynamics.yaml").read_text(encoding="utf-8"))["joints"]
TASKS = sorted(p.stem for p in TASK_DIR.glob("*.yaml"))
needs_model = pytest.mark.skipif(not (DEFAULT_MYOSIM_DIR / "myo_sim").is_dir(), reason="third_party/myo_sim not cloned")


@pytest.fixture(scope="module")
def models():
    return build_biohand_model(REFERENCE_V1).model, build_biohand_model().model


def test_version_2_is_version_1_plus_the_two_patches_of_the_rules():
    assert (*REFERENCE_V1, *[p["patch"] for p in RULES["patches_added"]]) == DEFAULT_PATCHES
    assert len(REFERENCE_V1) == 6


@needs_model
def test_finger_joints_carry_the_mean_of_the_measured_people(models):
    _, new = models
    for joint, row in FINGERS.items():
        k, b = (np.mean([v for v in row[key] if v is not None]) for key in ("values_Nm_per_rad", "damping_Nms_per_rad"))
        j = new.joint(joint)
        assert new.jnt_stiffness[j.id] == pytest.approx(k, rel=1e-3), joint          # relaxed muscles add nothing here
        assert new.dof_damping[j.dofadr[0]] == pytest.approx(b, rel=1e-3), joint
    assert new.opt.timestep == 0.0005


@needs_model
def test_everything_outside_the_fingers_is_unchanged(models):
    old, new = models
    for j in range(old.njnt):
        name, dof = old.joint(j).name, old.jnt_dofadr[j]
        if name not in FINGERS:
            assert old.jnt_stiffness[j] == new.jnt_stiffness[j] and old.dof_damping[dof] == new.dof_damping[dof], name
    for field in ("jnt_range", "body_pos", "site_pos", "geom_size", "actuator_gainprm", "actuator_biasprm", "actuator_lengthrange"):
        assert np.array_equal(getattr(old, field), getattr(new, field)), field


def test_only_the_pinch_task_changed():
    for task in TASKS:
        old, new = load_config_v1(task), load_config_d4(task)
        assert old.pop("patches") == list(REFERENCE_V1) and "patches" not in new
        assert (old == new) == (task != "pinch"), task
    old, new = load_config_v1("pinch"), load_config_d4("pinch")
    assert {k for k in new if new[k] != old.get(k)} == {"contact_model", "policy"}
    assert new["policy"]["target_angles_rad"] == old["policy"]["target_angles_rad"] and new["success"] == old["success"]


@needs_model
def test_pinch_is_the_setting_tested_in_d3():
    cfg, prep = prepared("pinch", "less_creep_elliptic_10_fast")
    m, _ = build_task_model(load_config("pinch"))
    assert load_config_d4("pinch")["policy"] == cfg["policy"]            # D5 changed its start: test_d5_pinch_start.py
    assert (m.opt.cone, m.opt.impratio, m.opt.timestep) == (mujoco.mjtCone.mjCONE_ELLIPTIC, 10.0, 0.0005)
    for field in ("pair_solref", "pair_solimp", "pair_friction", "jnt_stiffness", "dof_damping", "body_mass", "body_inertia", "eq_solref"):
        assert np.array_equal(getattr(m, field), getattr(prep.model, field)), field
    c = RULES["pinch_task"]["controller"]
    assert {k: cfg["policy"][k] for k in c} == c


@needs_model
def test_contact_settings_apply_to_the_pinch_only_and_are_recorded():
    pinch, meta = build_task_model(load_config("pinch"))
    assert np.allclose(pinch.pair_solimp[:, :5], two_pulps().solimp)
    texts = {f["contact_params"] for f in meta["fixtures"] if f["type"] == "contact_pair"}
    assert len(texts) == 1 and "measured fingertip pulp" in next(iter(texts)) and "without a source" in next(iter(texts))
    grip, _ = build_task_model(load_config("power_grip_proxy"))
    assert (grip.opt.cone, grip.opt.impratio) == (mujoco.mjtCone.mjCONE_PYRAMIDAL, 1.0)


@needs_model
def test_an_unknown_contact_setting_is_refused():
    cfg = load_config("pinch")
    with pytest.raises(ValueError, match="unknown pulp"):
        build_task_model({**cfg, "contact_model": {**cfg["contact_model"], "pulp": "soft"}})
    with pytest.raises(KeyError):
        build_task_model({**cfg, "contact_model": {**cfg["contact_model"], "friction_cone": "round"}})


def test_recorded_tasks_meet_the_acceptance_rules():
    s = json.loads((ROOT / "reports" / "P5" / "p5_tasks_summary.json").read_text(encoding="utf-8"))
    assert sorted(s) == TASKS
    for task, row in s.items():
        assert row["passed"] and row["healthy"] and row["deterministic"] and row["fine_dt_passed"], task
        meta = json.loads((ROOT / "reports" / "P5" / "tasks" / task / "summary.json").read_text(encoding="utf-8"))["meta"]
        assert tuple(meta["patches"]) == DEFAULT_PATCHES and meta["timestep_s"] == 0.0005, task


@needs_model
def test_playback_runs_have_a_frame_every_20_ms(tmp_path):
    """The command line once counted recording intervals in steps, which became four times shorter with this model."""
    from biohand import main
    assert main(["run-task", "thumb_opposition", "--out", str(tmp_path)]) == 0
    frames = json.loads((tmp_path / "thumb_opposition" / "playback.json").read_text(encoding="utf-8"))["frames"]
    assert np.allclose(np.diff([f["time_s"] for f in frames]), 0.02, atol=1e-9)


@needs_model
def test_the_acceptance_rules_were_checked_on_this_model():
    s = json.loads((ROOT / "reports" / "D4" / "acceptance.json").read_text(encoding="utf-8"))
    assert s["model_fingerprint_sha256"] == model_fingerprint(build_biohand_model().model)
    assert s["1_tasks"]["met"] and s["2_repeat"]["met"] and s["3_step"]["met"] and s["3_step"]["same_verdict_at_0p25ms"]
    assert s["3_step"]["limit_deg_without_contact"] == 2.0 and "at most 2 degrees" in RULES["accepted_if"]["3_step"]
    text = (ROOT / "reports" / "D4" / "D4_REPORT.md").read_text(encoding="utf-8")
    assert f"{s['3_step']['largest_without_contact_deg']:.2f}°" in text
    live = s["4_live"]
    assert live["limit"] == 0.95 and live["runs"]
    for run in live["runs"]:                              # busy and failed runs must be in the report too
        assert " | ".join(f"{m['realtime_factor']:.2f}" for m in run["modes"].values()) in text


@needs_model
def test_a_joint_without_weight_does_not_change_the_activations(models):
    """The solver leaves such joints out; their demand must not matter."""
    m = models[1]
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    rng = np.random.default_rng(0)
    w, tau = rng.choice([0.0, 0.2, 1.0], m.nv), rng.normal(0, 0.05, m.nv)
    a = solve_activations(m, d, tau, dof_weights=w).activation
    b = solve_activations(m, d, np.where(w == 0, 99.0, tau), dof_weights=w).activation
    assert np.array_equal(a, b) and not np.allclose(a, solve_activations(m, d, tau).activation)


def test_array_conversions_equal_the_single_ones():
    rng = np.random.default_rng(1)
    points, quats = rng.normal(0, 1, (20, 3)), rng.normal(0, 1, (20, 4))
    quats /= np.linalg.norm(quats, axis=1, keepdims=True)
    assert np.array_equal(mujoco_to_godot_points(points), [mujoco_to_godot_pos(p) for p in points])
    assert np.allclose(mujoco_to_godot_quats(quats), [mujoco_to_godot_quat(q) for q in quats], atol=1e-15)
    for bad in (points[0], np.full((2, 3), np.nan)):
        with pytest.raises(ValueError):
            mujoco_to_godot_points(bad)
    with pytest.raises(ValueError):
        mujoco_to_godot_quats(2 * quats)
