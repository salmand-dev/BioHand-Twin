"""M4: Ninapro DB9 pipeline. All recordings here are SYNTHETIC fixtures written by the tests; no real data."""

import io
import zipfile
from pathlib import Path

import numpy as np
import pytest
import yaml
from scipy.io import savemat

from realdata.ninapro import (
    SOURCE_DB,
    SPLIT,
    DataFormatError,
    iter_recordings,
    load_mapping,
    parse_mat,
    rom_comparison,
    segments,
    subject_split,
    to_model,
)
from simulation.myosim_source import DEFAULT_MYOSIM_DIR

ROOT = Path(__file__).resolve().parents[1]
MAPPING = load_mapping()
NAMES = list(MAPPING["angles"])            # the 22 names of Jarque-Bou et al. 2020, Fig. 4
GLOSSARY = yaml.safe_load((ROOT / "data/anatomy/glossary.yaml").read_text(encoding="utf-8"))
needs_model = pytest.mark.skipif(not (DEFAULT_MYOSIM_DIR / "myo_sim").is_dir(), reason="third_party/myo_sim not cloned")


def synthetic(subject=28, exercise=1, n=400, seed=0, names=NAMES, names_var="angles_order"):
    """A SYNTHETIC recording in the documented DB9 layout (values are random, not data)."""
    rng = np.random.default_rng(seed)
    restim = np.repeat([0, 1, 0, 2, 0], n // 5)
    return {"subject": np.array([[subject]]), "exercise": np.array([[exercise]]),
            "angles": rng.normal(0, 20, (len(restim), 22)), "restimulus": restim[:, None],
            "rerepetition": np.where(restim > 0, 1, 0)[:, None],
            names_var: np.array(names, dtype=object).reshape(1, -1)}


def model_joints():
    for v in GLOSSARY.values():
        if isinstance(v, list):
            names = {e.get("model_name") for e in v if isinstance(e, dict)}
            if "flexion_r" in names:
                return names
    raise AssertionError("glossary joint list not found")


def test_mapping_covers_every_db9_angle_once():
    assert len(NAMES) == 22 and len(set(NAMES)) == 22
    kinds = {k: v["kind"] for k, v in MAPPING["angles"].items()}
    assert sum(k == "direct" for k in kinds.values()) == 16
    assert {k for k, v in kinds.items() if v == "none"} == {"MCP2-3_A", "CMC1_F", "CMC1_A", "CMC5_F"}
    joints = model_joints()
    for name, m in MAPPING["angles"].items():
        for j in ([m["joint"]] if m["kind"] == "direct" else m.get("joints", [])):
            assert j in joints, (name, j)
    direct = [m["joint"] for m in MAPPING["angles"].values() if m["kind"] == "direct"]
    assert len(direct) == len(set(direct))
    assert MAPPING["units_status"].startswith("assumed")


def test_signs_follow_both_conventions():
    rec = parse_mat(synthetic(), MAPPING, "synthetic")
    rec.angles_deg[:] = 10.0
    m = to_model(rec, MAPPING)
    assert m["mp_flexion_r"][0] == pytest.approx(-np.radians(10))   # thumb: model + = extension
    assert m["ip_flexion_r"][0] == pytest.approx(-np.radians(10))
    assert m["flexion_r"][0] == pytest.approx(np.radians(10))       # wrist flexion + in both
    assert m["deviation_r"][0] == pytest.approx(np.radians(10))     # radial + in both
    assert "cmc_flexion_r" not in m and "mcp3_abduction_r" not in m


def test_names_found_by_content_and_bad_files_rejected():
    rec = parse_mat(synthetic(names_var="whatever_it_is_called"), MAPPING, "synthetic")
    assert rec.names == NAMES and rec.subject == 28
    shuffled = NAMES[::-1]
    rec = parse_mat(synthetic(names=shuffled), MAPPING, "synthetic")
    v = synthetic(names=shuffled)["angles"][:, 0]
    assert np.array_equal(rec.column(shuffled[0]), v)               # columns follow the file's order
    bad = synthetic()
    del bad["restimulus"]
    with pytest.raises(DataFormatError):
        parse_mat(bad, MAPPING, "synthetic")
    with pytest.raises(DataFormatError):
        parse_mat(synthetic(names=[f"X{i}" for i in range(22)]), MAPPING, "synthetic")
    short = synthetic()
    short["angles"] = short["angles"][:, :18]
    with pytest.raises(DataFormatError):
        parse_mat(short, MAPPING, "synthetic")


def test_segments():
    restim = np.array([0, 0, 3, 3, 3, 0, 3, 3, 5, 0])
    rep = np.array([0, 0, 1, 1, 1, 0, 2, 2, 1, 0])
    assert segments(restim, rep) == [(3, 1, 2, 5), (3, 2, 6, 8), (5, 1, 8, 9)]


def test_reads_nested_zips(tmp_path):
    inner = io.BytesIO()
    with zipfile.ZipFile(inner, "w") as z:
        for ex in (1, 2):
            buf = io.BytesIO()
            savemat(buf, synthetic(exercise=ex, seed=ex))
            z.writestr(f"s_28_E{ex}_angles.mat", buf.getvalue())
    with zipfile.ZipFile(tmp_path / "outer.zip", "w") as z:
        z.writestr("DB2/s_28_angles.zip", inner.getvalue())
    recs = list(iter_recordings(tmp_path))
    assert [r.exercise for r in recs] == [1, 2]
    assert recs[0].source.endswith("s_28_E1_angles.mat") and recs[0].angles_deg.shape == (400, 22)


def test_subject_split_is_disjoint_stratified_and_recorded():
    s = subject_split()
    sets = [set(s[k]) for k in ("train", "validation", "test")]
    assert not (sets[0] & sets[1] or sets[0] & sets[2] or sets[1] & sets[2])
    assert set().union(*sets) == set(range(1, 78))
    for db in ("DB1", "DB2", "DB5"):
        members = {k for k, d in SOURCE_DB.items() if d == db}
        assert all(members & x for x in sets), db                  # each source database in every set
    assert subject_split() == s                                     # deterministic
    recorded = yaml.safe_load(SPLIT.read_text(encoding="utf-8"))
    assert {k: recorded[k] for k in ("train", "validation", "test", "seed")} == \
        {k: s[k] for k in ("train", "validation", "test", "seed")}


def test_rom_comparison():
    v = {"j": np.concatenate([np.zeros(98), [2.0, -2.0]])}
    r = rom_comparison(v, {"j": (-1.0, 1.0)}, tolerance_rad=0.1)["j"]
    assert r["fraction_above"] == pytest.approx(0.01) and r["fraction_below"] == pytest.approx(0.01)


def test_no_ninapro_data_in_the_repository():
    tracked = [p for p in ROOT.rglob("*.mat") if "third_party" not in p.parts and ".venv" not in p.parts]
    assert tracked == []


@needs_model
def test_summary_end_to_end_on_synthetic_files(tmp_path):
    import importlib.util
    import sys
    sys.path.insert(0, str(ROOT / "scripts"))
    spec = importlib.util.spec_from_file_location("m4", ROOT / "scripts" / "m4_ninapro_kinematics.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    for subj, ex in ((28, 1), (28, 2), (9, 1)):
        savemat(tmp_path / f"S_{subj}_E{ex}_angles.mat", synthetic(subject=subj, exercise=ex, seed=subj + ex))
    out = mod.summarise(tmp_path)
    c = out["checks"]
    assert c["n_subjects"] == 2 and c["every_subject_in_exactly_one_split"]
    assert c["file_subject_numbers_match_db9_numbering"] and c["all_units_plausible_degrees"]
    assert set(out["joints"]) == {m["joint"] for m in MAPPING["angles"].values() if m["kind"] == "direct"} | \
        {"MCP3-4_A", "MCP4-5_A"}
    assert out["joints"]["flexion_r"]["n_subjects"] == 2
    assert "values" not in str(list(out["subjects"]["28"]))       # aggregates only, no samples


def _m4_script():
    import importlib.util
    import sys
    sys.path.insert(0, str(ROOT / "scripts"))
    spec = importlib.util.spec_from_file_location("m4", ROOT / "scripts" / "m4_ninapro_kinematics.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@needs_model
def test_decimation_to_100hz_and_streaming_per_subject(tmp_path):
    mod = _m4_script()
    assert mod.DECIMATE == {"DB1": 1, "DB2": 20, "DB5": 2}
    for subj, ex in ((28, 1), (9, 1)):                 # DB2 (2 kHz -> every 20th) and DB1 (100 Hz, all)
        savemat(tmp_path / f"S_{subj}_E{ex}_angles.mat", synthetic(subject=subj, exercise=ex))
    out = mod.summarise(tmp_path)["subjects"]
    # SYNTHETIC: 400 samples, movement samples at 80-159 and 240-319
    assert out["28"]["movement_samples_used_100Hz"] == 8
    assert out["9"]["movement_samples_used_100Hz"] == 160


@needs_model
def test_non_contiguous_subject_files_are_rejected(tmp_path):
    mod = _m4_script()
    for i, subj in enumerate((28, 9, 28)):
        savemat(tmp_path / f"{'abc'[i]}_S_{subj}_E{i + 1}_angles.mat", synthetic(subject=subj, exercise=i + 1))
    with pytest.raises(DataFormatError):
        mod.summarise(tmp_path)


def test_names_with_other_spelling_are_matched_and_diagnosed():
    from realdata.ninapro import describe_mat
    variant = [n.lower().replace("-", "_") for n in NAMES]          # e.g. "mcp2_3_a" for "MCP2-3_A"
    rec = parse_mat(synthetic(names=variant), MAPPING, "synthetic")
    assert rec.names == NAMES and rec.names_in_file == variant
    with pytest.raises(DataFormatError, match="best candidate 'angles_order' matches 0"):
        parse_mat(synthetic(names=[f"X{i}" for i in range(22)]), MAPPING, "synthetic")
    d = {r["name"]: r for r in describe_mat(synthetic())}
    assert d["angles"]["shape"] == [400, 22] and "strings" not in d["angles"]   # no sample values
    assert d["angles_order"]["strings"][:2] == NAMES[:2]


#: The order_of_angles variable as seen on Colab in S10_E2_A1.mat (names only; no data).
FILE_NAMES = ["1:CMC1_f", "2:CMC1_a", "3:MCP1", "4:IP1", "5:MCP2_f", "6:MCP2_a", "7:PIP2", "8:MCP3_f", "9:PIP3",
              "10:MCP4_f", "11:MCP4_a", "12:PIP4", "13:CMC5", "14:MCP5_f", "15:MCP5_a", "16:PIP5", "17:DIP2",
              "18:DIP3", "19:DIP4", "20:DIP5", "21:WRIST_F", "22:WRIST_A"]


def test_real_file_names_map_through_the_aliases():
    from realdata.ninapro import name_lookup, normalise_name
    lookup = name_lookup(MAPPING)                                       # raises if two names collide
    assert {lookup[normalise_name(n.split(":", 1)[1])] for n in FILE_NAMES} == set(NAMES)
    rec = parse_mat(synthetic(names=FILE_NAMES, names_var="order_of_angles"), MAPPING, "synthetic")
    assert rec.names[20:] == ["WRIST_F", "WRIST_D"]
    assert rec.names[5] == "MCP2-3_A" and rec.names[10] == "MCP3-4_A" and rec.names[14] == "MCP4-5_A"
    assert rec.names[2] == "MCP1_F" and rec.names[12] == "CMC5_F"
    assert sorted(rec.names) == sorted(NAMES)
    swapped = FILE_NAMES.copy()
    swapped[0], swapped[1] = swapped[1], swapped[0]                     # "2:..." in column 1
    with pytest.raises(DataFormatError, match="is in column 1"):
        parse_mat(synthetic(names=swapped), MAPPING, "synthetic")


@needs_model
def test_summary_records_spread_of_unused_columns(tmp_path):
    mod = _m4_script()
    v = synthetic()
    v["angles"][:, NAMES.index("MCP2-3_A")] = 0.0                       # SYNTHETIC: an excluded, constant column
    savemat(tmp_path / "S_28_E1_angles.mat", v)
    std = mod.summarise(tmp_path)["checks"]["unused_columns_max_std_deg"]
    assert std["MCP2-3_A"] == 0.0 and std["CMC1_F"] > 0 and set(std) == {"MCP2-3_A", "CMC1_F", "CMC1_A", "CMC5_F"}


def test_units_check_ignores_and_reports_all_missing_columns():
    from realdata.ninapro import check_units
    rec = parse_mat(synthetic(), MAPPING, "synthetic")
    rec.angles_deg[:, NAMES.index("MCP2-3_A")] = np.nan               # SYNTHETIC: an excluded, empty column
    u = check_units(rec)
    assert u["plausible_degrees"] and u["all_missing_columns"] == ["MCP2-3_A"]
    rec.angles_deg[:] = np.radians(rec.angles_deg)                     # values in radians: spans far below 5
    assert not check_units(rec)["plausible_degrees"]


@needs_model
def test_all_missing_unused_column_is_counted_not_hidden(tmp_path):
    mod = _m4_script()
    v = synthetic()
    v["angles"][:, NAMES.index("MCP2-3_A")] = np.nan
    savemat(tmp_path / "S_28_E1_angles.mat", v)
    c = mod.summarise(tmp_path)["checks"]
    assert c["unused_columns_files_all_missing"]["MCP2-3_A"] == 1 and c["all_missing_columns_seen"] == ["MCP2-3_A"]
    assert c["all_units_plausible_degrees"]
