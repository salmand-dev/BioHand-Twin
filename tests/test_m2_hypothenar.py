"""M2: hypothenar muscles from Mirakhorlo et al. 2016, added only where the pre-set rules allow."""

import copy
import json
from pathlib import Path

import pytest
import yaml

from simulation.myosim_source import DEFAULT_MYOSIM_DIR, build_myohand
from simulation.patches import DEFAULT_PATCHES, Patch, PatchError, build_biohand_model

ROOT = Path(__file__).resolve().parents[1]
SOURCE = yaml.safe_load((ROOT / "data/sources/mirakhorlo2016_hypothenar.yaml").read_text(encoding="utf-8"))
DERIVATION = json.loads((ROOT / "reports/M2/hypothenar_derivation.json").read_text(encoding="utf-8"))
needs_model = pytest.mark.skipif(not (DEFAULT_MYOSIM_DIR / "myo_sim").is_dir(), reason="third_party/myo_sim not cloned")


@pytest.mark.parametrize("name", list(SOURCE["muscles"]))
def test_transcribed_pcsa_matches_the_papers_formula(name):
    m = SOURCE["muscles"][name]
    assert m["mass_g"] / (0.0010567 * m["fibre_mm"]) == pytest.approx(m["pcsa_mm2"], rel=0.02)


def test_decisions_follow_the_preset_rules():
    d = DERIVATION["decisions"]
    assert d["FDM_r"]["R1"]["result"].startswith("labels swapped")
    assert d["FDM_r"]["R2"]["result"] == "pass" and d["FDM_r"]["added"] is True
    assert d["ADM_r"]["R1"]["result"] == "labels consistent"
    assert d["ADM_r"]["R3"]["result"].startswith("UI_UB5 represents ADM") and d["ADM_r"]["added"] is False
    assert d["ODM_r"]["added"] is False
    assert DERIVATION["added"] == ["FDM_r"]


def test_patch_is_part_of_the_reference_model():
    assert "hypothenar_v1" in DEFAULT_PATCHES
    assert [c["actuator"] for c in Patch.load("hypothenar_v1").data["changes"]] == ["FDM_r"]


@needs_model
def test_fdm_force_and_actions_in_the_model():
    import mujoco

    from simulation.muscles import moment_arm_matrix
    m = build_biohand_model().model
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    a = m.actuator("FDM_r").id
    expected = SOURCE["muscles"]["FDM_r"]["pcsa_mm2"] * SOURCE["specific_tension"]["value_N_per_mm2"]
    assert m.actuator_gainprm[a, 2] == pytest.approx(expected)
    r = moment_arm_matrix(m, d)
    assert r[a, m.jnt_dofadr[m.joint("mcp5_flexion_r").id]] > 0      # flexes the proximal phalanx
    assert r[a, m.jnt_dofadr[m.joint("mcp5_abduction_r").id]] < 0    # moves it away from the ring finger
    crossed = {m.joint(j).name for j in range(m.njnt) if abs(r[a, m.jnt_dofadr[j]]) > 1e-6}
    assert crossed <= {"mcp5_flexion_r", "mcp5_abduction_r"}


@needs_model
def test_tampered_force_is_rejected():
    p = Patch.load("hypothenar_v1")
    data = copy.deepcopy(p.data)
    data["changes"][0]["force_N"] *= 3
    with pytest.raises(PatchError):
        Patch(p.patch_id, data).validate(build_myohand("fragment").model)
