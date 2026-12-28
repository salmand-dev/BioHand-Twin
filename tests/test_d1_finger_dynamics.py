"""D1: published mass properties of the phalanges and measured finger joint damping (patch finger_dynamics_v1)."""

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

from d1_finger_dynamics import BASE, FINGER_JOINTS, PATCH, VARIANTS, half_time, prepared, simulate

from simulation.myosim_source import DEFAULT_MYOSIM_DIR, build_myohand
from simulation.patches import INERTIA_ORDER, Patch, PatchError, build_biohand_model, inertia_matrix

SOURCE = yaml.safe_load((ROOT / "data" / "sources" / "hand_segment_dynamics.yaml").read_text(encoding="utf-8"))
PHALANGES = [n for n in SOURCE["segments"] if "ph" in n]
needs_model = pytest.mark.skipif(not (DEFAULT_MYOSIM_DIR / "myo_sim").is_dir(), reason="third_party/myo_sim not cloned")


@pytest.fixture(scope="module")
def upstream():
    return build_myohand("fragment")


@pytest.fixture(scope="module")
def models():
    return build_biohand_model(BASE).model, build_biohand_model((*BASE, PATCH)).model


@pytest.fixture(scope="module")
def evidence():
    return json.loads((ROOT / "reports" / "D1" / "finger_dynamics.json").read_text(encoding="utf-8"))


def test_source_table_adds_up_to_the_hand_of_the_parent_model():
    bodies = json.loads((ROOT / "data" / "reference_osim_inventory.json").read_text())["mobl_arms_bimanual"]["bodies"]
    hand = next(b["mass_kg"] for b in bodies if b["name"] == "hand_r")
    assert len(SOURCE["segments"]) == 20
    # 20 masses rounded to 0.1 g
    assert sum(r["mass"] for r in SOURCE["segments"].values()) == pytest.approx(hand, abs=0.001)


@pytest.mark.parametrize("name", [n for n in SOURCE["segments"] if n != "carpal_bones"])
def test_source_inertia_is_that_of_a_round_bone(name):
    low, mid, high = np.linalg.eigvalsh(inertia_matrix([SOURCE["segments"][name][k] for k in INERTIA_ORDER]))
    assert 0 < low < mid
    assert mid == pytest.approx(high, rel=0.005)       # a mistyped digit would break this


@needs_model
def test_patch_changes_only_the_phalanges_and_their_flexion_damping(models):
    old, new = models
    assert len(PHALANGES) == 12
    for b in range(old.nbody):
        name = old.body(b).name
        same = old.body_mass[b] == new.body_mass[b] and np.array_equal(old.body_inertia[b], new.body_inertia[b])
        assert same == (name not in PHALANGES), name
    for j in range(old.njnt):
        d, name = old.jnt_dofadr[j], old.joint(j).name
        assert (old.dof_damping[d] != new.dof_damping[d]) == (name in FINGER_JOINTS), name
    for field in ("dof_armature", "jnt_stiffness", "jnt_range", "actuator_gainprm", "actuator_lengthrange", "body_pos", "site_pos"):
        assert np.array_equal(getattr(old, field), getattr(new, field)), field


@needs_model
def test_built_model_has_the_source_values(models):
    new = models[1]
    for name in PHALANGES:
        b, row = new.body(name).id, SOURCE["segments"][name]
        rot = np.zeros(9)
        mujoco.mju_quat2Mat(rot, new.body_iquat[b])
        r = rot.reshape(3, 3)
        assert new.body_mass[b] == pytest.approx(row["mass"])
        assert np.allclose(new.body_ipos[b], row["com"])
        assert np.allclose(r @ np.diag(new.body_inertia[b]) @ r.T, inertia_matrix([row[k] for k in INERTIA_ORDER]),
                           rtol=0, atol=1e-6 * row["zz"])
    for joint in FINGER_JOINTS:
        key = {"mcp": "mcp", "pm": "pip", "md": "dip"}[joint.split("_")[0][:-1]]
        assert new.dof_damping[new.joint(joint).dofadr[0]] == pytest.approx(SOURCE["damping_Nms_per_rad"][key])


@needs_model
@pytest.mark.parametrize(("index", "key", "value", "message"), [
    (0, "mass_kg", 0.02, "differ from the source"),
    (0, "inertia_kgm2", [1e-4, 1e-4, 1e-4, 0.0, 0.0, 0.0], "differ from the source"),
    (0, "upstream_mass_kg", 0.02, "upstream mass or inertia changed"),
    (12, "damping_Nms_per_rad", 0.02, "!= source"),
    (12, "upstream_value_Nms_per_rad", 0.1, "upstream damping changed"),
    (15, "evidence", "measured", "only the index finger was measured"),
])
def test_patch_refuses_values_that_are_not_from_the_source(upstream, index, key, value, message):
    data = copy.deepcopy(Patch.load(PATCH).data)
    data["changes"][index][key] = value
    with pytest.raises(PatchError, match=message):
        Patch(PATCH, data).validate(upstream.model, upstream.spec)


def test_half_time_interpolates_and_handles_both_directions():
    t = np.array([0.0, 1.0, 2.0, 3.0])
    assert half_time(t, np.array([0.0, 0.0, 4.0, 4.0])) == pytest.approx(1.5)
    assert half_time(t, np.array([1.0, 0.0, -1.0, -3.0])) == pytest.approx(2.0)


@needs_model
def test_variants_mix_the_two_changes():
    damping = {v: prepared("pinch", v, 0.002)[1].model for v in VARIANTS}
    dof = damping["old"].joint("mcp2_flexion_r").dofadr[0]
    body = damping["old"].body("2proxph_r").id
    assert [float(damping[v].dof_damping[dof]) for v in VARIANTS] == [0.05, 0.05, 0.0142, 0.0142]
    assert [float(damping[v].body_mass[body]) for v in VARIANTS] == [0.01, 0.0158, 0.01, 0.0158]


@needs_model
@pytest.mark.parametrize("variant", ["old", "both"])
def test_recorded_pinch_results_can_be_repeated(evidence, variant):
    run = simulate(("pinch", variant, 0.002, None))
    recorded = {c["metric"]: c["observed"] for c in evidence["tasks"]["pinch"][variant]["checks"]}
    assert run["passed"] == evidence["tasks"]["pinch"][variant]["passed"]
    # Contact is sensitive to the last digits, so another processor gives another force. GitHub's computers gave 0.74 N
    # for "old" (Linux) and 0.46 N for "both" (Linux, and one of two Windows runs), against 0.80 N and 0.40 N in the
    # evidence. The verdict must be the same everywhere.
    assert run["metrics"]["pinch_force_mean_last_0p5s"] == pytest.approx(recorded["pinch_force_mean_last_0p5s"], abs=0.1)


def test_adoption_follows_the_rules_fixed_in_advance(evidence):
    from simulation.patches import DEFAULT_PATCHES
    a = evidence["adoption"]
    assert a["adopt"] == (a["1_healthy"] and a["2_timestep"] and not a["4_tasks_that_no_longer_pass"])
    assert a["4_tasks_that_no_longer_pass"] == ["pinch", "rest_neutral"]
    assert (PATCH in DEFAULT_PATCHES) == a["adopt"]


def test_old_values_repeat_the_pinch_result_of_n3(evidence):
    n3 = json.loads((ROOT / "reports" / "N3" / "v1" / "uncertainty_summary.json").read_text(encoding="utf-8"))
    assert evidence["uncertainty_study_sha256"] == n3["study_sha256"]
    assert evidence["pinch_400_runs"]["old"]["criteria_met_share"] == n3["tasks"]["pinch"]["success_criteria_met_share"]


def test_report_numbers_match_the_evidence(evidence):
    text = (ROOT / "reports" / "D1" / "D1_REPORT.md").read_text(encoding="utf-8")
    label = {"old": "Old", "inertia_only": "New inertia only", "damping_only": "New damping only", "both": "Both"}
    runs, follow = evidence["pinch_400_runs"], evidence["pinch_contact_follow_up"]["criteria_met_share"]
    for v, name in label.items():
        row = next(line for line in text.splitlines() if line.startswith(f"| {name} |") and " N |" in line)
        assert f"{runs[v]['criteria_met_share']:.0%}".replace("%", " %") in row
        assert f"{runs[v]['mean_force_N_p5_p50_p95'][1]:.2f} N" in row
        if v != "old":
            assert f"| {runs[v]['only_old_met']} | {runs[v]['only_this_met']} |" in row
        assert f"| {name} | {follow[v]['default_contact']:.0%} | {follow[v]['stiffer_contact']:.0%} |".replace("%", " %") in text
    for joint, key in (("MCP", "mcp2_flexion_r"), ("PIP", "pm2_flexion_r"), ("DIP", "md2_flexion_r")):
        times = [f"{evidence['hand_closing'][v][key]['half_way_s']:.3f} s" for v in VARIANTS]
        assert f"| {joint} | " + " | ".join(times) + " |" in text
