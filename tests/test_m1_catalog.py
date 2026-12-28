"""M1 tests: the anatomical muscle catalog and the innervation map."""

import copy
import importlib.util
from pathlib import Path

import pytest

from simulation.anatomy_catalog import EVIDENCE_STATES, Catalog, CatalogError, parameter_table
from simulation.myosim_source import DEFAULT_MYOSIM_DIR

ROOT = Path(__file__).resolve().parents[1]
needs_model = pytest.mark.skipif(not (DEFAULT_MYOSIM_DIR / "myo_sim").is_dir(), reason="third_party/myo_sim not cloned")


@pytest.fixture(scope="module")
def cat():
    return Catalog.load()


@pytest.fixture(scope="module")
def model():
    from simulation.patches import build_biohand_model
    return build_biohand_model().model


# ---------- data only ----------

def test_catalog_and_innervation_are_consistent(cat):
    cat.validate()


def test_ids_are_unique_across_muscles_and_parts(cat):
    ids = list(cat.muscles) + list(cat.parts)
    duplicates = {i for i in ids if ids.count(i) > 1 and not (i in cat.muscles and cat.parts.get(i, None)
                                                              and cat.parts[i].muscle_id == i)}
    assert not duplicates


def test_requested_muscles_are_all_catalogued(cat):
    requested = {2478, 2481, 2482, 2483, 2486, 2491, 2492, 2493, 2497, 2499, 2500, 2506, 2507, 2515, 2516, 2517, 2518,
                 2520, 2521, 2522, 2525, 2526, 2529, 2530, 2531, 2532, 2533, 2534}
    assert {m["ta2"]["id"] for m in cat.data["muscles"]} == requested


def test_every_part_has_a_sourced_nerve(cat):
    for pid in cat.parts:
        links = cat.nerve_links(pid)
        assert links, pid
        assert all(lk.extract and lk.page for lk in links), pid


def test_nerve_lookup_both_ways(cat):
    """A user can pick a nerve and see its muscles, or pick a muscle and see its nerve."""
    radial = cat.muscles_of_nerve("radial")
    assert "extensor_indicis" in radial and "flexor_carpi_radialis" not in radial
    assert {lk.nerve for lk in cat.nerve_links("flexor_pollicis_brevis_superficial")} == {"median"}
    assert {lk.nerve for lk in cat.nerve_links("flexor_pollicis_brevis_deep")} == {"ulnar"}
    assert {lk.nerve for lk in cat.nerve_links("fdp_index")} == {"median", "ulnar"}


def test_split_supplies_follow_the_source(cat):
    assert {lk.nerve for lk in cat.nerve_links("lumbrical_1")} == {"median"}
    assert {lk.nerve for lk in cat.nerve_links("lumbrical_4")} == {"ulnar"}
    assert all(lk.nerve == "ulnar" for p in ("dorsal_interosseous_1", "palmar_interosseous_3")
               for lk in cat.nerve_links(p))


def test_unknown_names_and_missing_sources_are_rejected(cat):
    broken = copy.deepcopy(cat.innervation)
    broken["links"][0]["muscles"] = ["not_a_muscle"]
    with pytest.raises(CatalogError):
        Catalog(cat.data, broken).validate()
    broken = copy.deepcopy(cat.innervation)
    broken["links"][0]["extract"] = ""
    with pytest.raises(CatalogError):
        Catalog(cat.data, broken).validate()
    broken = copy.deepcopy(cat.data)
    broken["muscles"][0]["origin"] = ""
    with pytest.raises(CatalogError):
        Catalog(broken, cat.innervation).validate()


def test_crosscheck_status_is_stated(cat):
    assert cat.innervation["modern_crosscheck"] == "not_done"


# ---------- with the model ----------

@needs_model
def test_every_actuator_maps_to_exactly_one_part(cat, model):
    cat.validate([model.actuator(i).name for i in range(model.nu)])
    for i in range(model.nu):
        cat.part_for_actuator(model.actuator(i).name)


@needs_model
def test_parameters_carry_evidence_states(cat, model):
    table = parameter_table(model, cat)
    assert len(table) == model.nu
    for row in table.values():
        for entry in row.values():
            assert entry["evidence"] in EVIDENCE_STATES
            assert (entry["value"] is None) == (entry["evidence"] == "unavailable")
    assert table["APB_r"]["pcsa_m2"]["evidence"] == "literature sourced"
    assert table["FCR_r"]["optimal_fibre_length_m"]["evidence"] == "unavailable"
    assert table["FCR_r"]["peak_force_N"]["value"] == pytest.approx(model.actuator_gainprm[model.actuator("FCR_r").id, 2])


@needs_model
def test_generated_docs_are_current(tmp_path):
    spec = importlib.util.spec_from_file_location("m1gen", ROOT / "scripts" / "m1_generate_catalog_docs.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    for fresh in mod.generate(tmp_path):
        committed = ROOT / fresh.relative_to(tmp_path)
        assert committed.read_text(encoding="utf-8") == fresh.read_text(encoding="utf-8"), committed.name
