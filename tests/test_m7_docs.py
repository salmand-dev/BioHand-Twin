"""M7: the assumptions register, the data-format page and the validation report point to real files, and the
key numbers in the validation report are the numbers in the evidence files."""

import json
import math
import re
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
DOCS = {
    "assumptions": ROOT / "docs" / "SCIENTIFIC_ASSUMPTIONS.md",
    "schema": ROOT / "docs" / "DATASET_SCHEMA.md",
    "validation": ROOT / "reports" / "M7" / "VALIDATION_REPORT.md",
}
CLASSES = {"measured", "literature", "inherited", "estimated", "tuned", "design", "illustrative", "unavailable"}
PATH = re.compile(r"`((?:docs|data|reports|scripts|simulation|neuromuscular|livelink|realdata|schemas|godot_app|tests|notebooks)"
                  r"/[^`*<>\s]+?\.(?:md|yaml|json|py|gd|ipynb))`")


@pytest.mark.parametrize("name", list(DOCS))
def test_every_file_named_exists(name):
    text = DOCS[name].read_text(encoding="utf-8")
    named = sorted(set(PATH.findall(text)))
    assert named, name
    # godot_app/local_assets/ holds files built locally and never committed (bone geometry, fitted shapes)
    missing = [p for p in named if not (ROOT / p).is_file() and not p.startswith("godot_app/local_assets/")]
    assert missing == [], missing


def test_assumption_rows_have_a_valid_class_and_unique_ids():
    rows = [r for r in DOCS["assumptions"].read_text(encoding="utf-8").splitlines() if re.match(r"\| [A-Z]\d+ \|", r)]
    assert len(rows) >= 35
    ids = [r.split("|")[1].strip() for r in rows]
    assert len(ids) == len(set(ids))
    for r in rows:
        cls = r.split("|")[3].strip()
        assert cls in CLASSES, r
        assert re.search(r"`[^`]+`", r.split("|")[4]), r          # every row names its file


def test_validation_report_numbers_match_the_evidence():
    text = DOCS["validation"].read_text(encoding="utf-8")
    ma = json.loads((ROOT / "reports/P8/moment_arm_validation.json").read_text(encoding="utf-8"))
    assert ma["wrist_measured_garland2018"]["n_passed"] == 8 and "**8 of 12 pass**" in text
    assert ma["index_mcp_derived_lee2015"]["n_passed"] == 10 and "**10 of 12 pass**" in text
    tasks = json.loads((ROOT / "reports/P5/p5_tasks_summary.json").read_text(encoding="utf-8"))
    assert len(tasks) == 8 and all(t["deterministic"] and t["passed"] == t["fine_dt_passed"] for t in tasks.values())
    assert all(t["passed"] for t in tasks.values()) and "8 of 8 pass" in text
    m3 = json.loads((ROOT / "reports/M3/neural_experiments.json").read_text(encoding="utf-8"))
    assert f"{m3['motor_unit_pool']['max_force_units']:.2f}" in text
    stiff = m3["open_vs_closed_loop"]["wrist_stiffness_x1.5"]

    assert f"{math.degrees(stiff['open_loop']['final_error_rad']):.2f}°" in text
    assert f"{math.degrees(stiff['closed_loop']['final_error_rad']):.2f}°" in text
    m4 = json.loads((ROOT / "reports/M4/db9_kinematics_summary.json").read_text(encoding="utf-8"))
    assert m4["checks"]["n_subjects"] == 77 and "77 subjects" in text
    assert f"{math.degrees(m4['joints']['md4_flexion_r']['median_p1_rad']):.0f}°".replace("-", "−") in text
    assert "clinically validated" in text.lower() and "Nothing in this project is clinically validated" in text


def test_every_source_record_names_a_licence():
    for p in sorted((ROOT / "data" / "sources").glob("*.yaml")):
        assert re.search(r"^\s*licence:", p.read_text(encoding="utf-8"), re.MULTILINE), p.name
    audit = yaml.safe_load((ROOT / "data/sources/ninapro_licence_audit.yaml").read_text(encoding="utf-8"))
    assert all("licence" in d for d in audit["datasets"].values())
    cat = yaml.safe_load((ROOT / "data/anatomy/muscle_catalog.yaml").read_text(encoding="utf-8"))
    assert all("licence" in s or "use" in s for s in cat["sources"].values())
