"""Anatomical muscle catalog and innervation map (M1): loading, lookup and consistency checks.

Data live in data/anatomy/muscle_catalog.yaml and data/anatomy/innervation.yaml. This module adds no values of its
own: numeric muscle parameters are read from the model and from data/sources/, each with an evidence state.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

ROOT = Path(__file__).resolve().parents[1]
CATALOG_PATH = ROOT / "data" / "anatomy" / "muscle_catalog.yaml"
INNERVATION_PATH = ROOT / "data" / "anatomy" / "innervation.yaml"
MIRAKHORLO_PATHS = (ROOT / "data" / "sources" / "mirakhorlo2016_thumb.yaml",
                    ROOT / "data" / "sources" / "mirakhorlo2016_hypothenar.yaml")

#: Evidence states for every parameter, as agreed for the expansion.
EVIDENCE_STATES = ("experimentally sourced", "literature sourced", "inherited from reference model", "estimated",
                   "unavailable")
MAPPINGS = ("direct", "head", "inferred_by_position", "none")


class CatalogError(ValueError):
    """Raised when the catalog or the innervation map is inconsistent."""


@dataclass(frozen=True)
class Part:
    """One modelled unit of a muscle: the whole muscle, one head, or its slip to one digit."""

    id: str
    muscle_id: str
    actuators: tuple[str, ...]
    mapping: str
    note: str


@dataclass(frozen=True)
class NerveLink:
    nerve: str
    branch: str | None
    roots: tuple[str, ...]
    page: int
    extract: str
    note: str


class Catalog:
    def __init__(self, catalog: dict[str, Any], innervation: dict[str, Any]) -> None:
        self.data = catalog
        self.innervation = innervation
        self.muscles: dict[str, dict[str, Any]] = {m["id"]: m for m in catalog["muscles"]}
        self.parts: dict[str, Part] = {}
        for m in catalog["muscles"]:
            for p in m["parts"]:
                self.parts[p["id"]] = Part(p["id"], m["id"], tuple(p.get("actuators", [])), p["mapping"],
                                           str(p.get("note", p.get("not_simulated_reason", ""))))
        self.nerves: dict[str, dict[str, Any]] = {n["id"]: n for n in innervation["nerves"]}
        self.branches: dict[str, tuple[str, dict[str, Any]]] = {
            b["id"]: (n["id"], b) for n in innervation["nerves"] for b in n.get("branches", [])}

    @classmethod
    def load(cls) -> Catalog:
        return cls(yaml.safe_load(CATALOG_PATH.read_text(encoding="utf-8")),
                   yaml.safe_load(INNERVATION_PATH.read_text(encoding="utf-8")))

    def part_for_actuator(self, actuator: str) -> Part:
        hits = [p for p in self.parts.values() if actuator in p.actuators]
        if len(hits) != 1:
            raise CatalogError(f"{actuator}: {len(hits)} catalog parts, expected 1")
        return hits[0]

    def nerve_links(self, part_id: str) -> list[NerveLink]:
        """Nerve links for one part; a link given for the whole muscle applies to each of its parts."""
        muscle_id = self.parts[part_id].muscle_id
        out = []
        for link in self.innervation["links"]:
            if part_id in link.get("parts", []) or muscle_id in link.get("muscles", []):
                out.append(NerveLink(link["nerve"], link.get("branch"), tuple(link.get("roots", [])), int(link["page"]),
                                     link["extract"], str(link.get("note", ""))))
        return out

    def muscles_of_nerve(self, nerve: str) -> list[str]:
        """Part ids that the source lists for a nerve, directly or through a branch."""
        return sorted(pid for pid in self.parts if any(link.nerve == nerve for link in self.nerve_links(pid)))

    def validate(self, model_actuators: list[str] | None = None) -> None:
        ids = [m["id"] for m in self.data["muscles"]]
        if len(ids) != len(set(ids)):
            raise CatalogError("duplicate muscle ids")
        part_ids = [p["id"] for m in self.data["muscles"] for p in m["parts"]]
        if len(part_ids) != len(set(part_ids)) or set(part_ids) & set(ids) - set(part_ids):
            raise CatalogError("duplicate part ids")
        ta2 = [m["ta2"]["id"] for m in self.data["muscles"]]
        if len(ta2) != len(set(ta2)):
            raise CatalogError("duplicate TA2 ids")
        for m in self.data["muscles"]:
            if m["region"] not in self.data["regions"]:
                raise CatalogError(f"{m['id']}: unknown region")
            for key in ("origin", "insertion"):
                if not str(m.get(key, "")).strip():
                    raise CatalogError(f"{m['id']}: {key} missing")
            if not m.get("gray1918", {}).get("page"):
                raise CatalogError(f"{m['id']}: source page missing")
            for p in m["parts"]:
                if p["mapping"] not in MAPPINGS:
                    raise CatalogError(f"{p['id']}: unknown mapping {p['mapping']!r}")
                if (p["mapping"] == "none") != (not p.get("actuators")):
                    raise CatalogError(f"{p['id']}: mapping and actuators disagree")
                if p["mapping"] == "none" and not p.get("not_simulated_reason"):
                    raise CatalogError(f"{p['id']}: not simulated without a reason")
        for pid in self.parts:
            if not self.nerve_links(pid):
                raise CatalogError(f"{pid}: no nerve link")
        for link in self.innervation["links"]:
            if link["nerve"] not in self.nerves:
                raise CatalogError(f"unknown nerve {link['nerve']!r}")
            branch = link.get("branch")
            if branch is not None and self.branches.get(branch, ("",))[0] != link["nerve"]:
                raise CatalogError(f"branch {branch!r} is not a branch of {link['nerve']!r}")
            for name in link.get("muscles", []):
                if name not in self.muscles:
                    raise CatalogError(f"innervation names unknown muscle {name!r}")
            for name in link.get("parts", []):
                if name not in self.parts:
                    raise CatalogError(f"innervation names unknown part {name!r}")
            if not link.get("extract") or not link.get("page"):
                raise CatalogError("every nerve link needs a source extract and page")
        if model_actuators is not None:
            mapped = [a for p in self.parts.values() for a in p.actuators]
            if sorted(mapped) != sorted(model_actuators):
                missing = sorted(set(model_actuators) - set(mapped))
                extra = sorted(set(mapped) - set(model_actuators))
                raise CatalogError(f"actuator mapping mismatch: unmapped {missing}, unknown {extra}")
            if len(mapped) != len(set(mapped)):
                raise CatalogError("an actuator is mapped to more than one part")


def parameter_table(model: Any, catalog: Catalog) -> dict[str, dict[str, dict[str, Any]]]:
    """Muscle parameters per actuator, each with a value (SI units) and an evidence state.

    Peak force comes from the compiled model. Fibre length, PCSA and pennation exist only for the muscles taken from
    Mirakhorlo et al. 2016 (one specimen), and for opponens pollicis from the same table. MuJoCo's L0 is a length normalisation, not an optimal fibre length, and
    the model's tendons are inextensible, so these are reported as unavailable rather than derived.
    """
    mira: dict[str, Any] = {}
    for path in MIRAKHORLO_PATHS:
        mira.update(yaml.safe_load(path.read_text(encoding="utf-8"))["muscles"])
    table: dict[str, dict[str, dict[str, Any]]] = {}
    for a in range(model.nu):
        name = model.actuator(a).name
        force = float(model.actuator_gainprm[a, 2])
        row: dict[str, dict[str, Any]] = {}
        if name in mira:
            src = mira[name]
            if "note" in src:   # morphology only: the model keeps its source force
                row["peak_force_N"] = {"value": round(force, 3), "evidence": "inherited from reference model",
                                       "source": "MyoHand (added by the MyoSuite authors)"}
            else:
                row["peak_force_N"] = {"value": round(force, 3), "evidence": "estimated",
                                       "source": "PCSA x specific tension (Mirakhorlo et al. 2016; O'Brien et al. 2010)"}
            row["pcsa_m2"] = {"value": src["pcsa_mm2"] * 1e-6, "evidence": "literature sourced",
                              "source": "Mirakhorlo et al. 2016, Table 2 (one specimen)"}
            row["optimal_fibre_length_m"] = {"value": src["fibre_mm"] * 1e-3, "evidence": "literature sourced",
                                             "source": "Mirakhorlo et al. 2016, Table 2 (one specimen)"}
            row["pennation_rad"] = {"value": float(src["pennation_deg"]) * 3.141592653589793 / 180.0,
                                    "evidence": "literature sourced", "source": "Mirakhorlo et al. 2016, Table 2"}
        else:
            note = "MoBL-ARMS / 2nd-Hand via MyoHand"
            if name == "EDC5_r":
                note = "MoBL-ARMS source value restored by patch muscle_fixes_v1"
            row["peak_force_N"] = {"value": round(force, 3), "evidence": "inherited from reference model", "source": note}
            for key in ("pcsa_m2", "optimal_fibre_length_m", "pennation_rad"):
                row[key] = {"value": None, "evidence": "unavailable", "source": "not in the model or a retrieved source"}
        row["tendon_slack_length_m"] = {"value": None, "evidence": "unavailable",
                                        "source": "the model's tendons are inextensible, so it has no slack length"}
        table[name] = row
    return table
