"""N2 step 1: the mesh-source audit covers every catalog muscle and records a licence and a verdict basis."""

from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
AUDIT = yaml.safe_load((ROOT / "data/sources/anatomical_meshes_audit.yaml").read_text(encoding="utf-8"))
CATALOG = yaml.safe_load((ROOT / "data/anatomy/muscle_catalog.yaml").read_text(encoding="utf-8"))


def test_every_catalog_muscle_has_a_bodyparts3d_entry():
    mapping = AUDIT["bodyparts3d_right_side"]
    ids = {m["id"] for m in CATALOG["muscles"]}
    assert set(mapping) == ids
    assert [k for k, v in mapping.items() if not v] == ["palmaris_brevis"]
    assert all(i.startswith("FMA") for v in mapping.values() for i in v)


def test_every_candidate_states_a_licence_and_its_evidence():
    for name, c in AUDIT["candidates"].items():
        assert c["licence"], name
        assert c.get("licence_evidence") or c.get("verdict"), name
    assert "NOT VERIFIED" in AUDIT["candidates"]["open3dmodel_anatomytool"]["licence_evidence"]
