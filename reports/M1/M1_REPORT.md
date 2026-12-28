# M1 — Anatomy and Innervation Catalog: Report

- Date: 2026-11-07
- Plan: `docs/NEUROMUSCULAR_PLAN.md`, M1. Reference choice: option A (owner, 2026-11-07).
- Evidence: `reports/M1/test_run_output.txt`.
- Scope: data and documents only. **The physics model is unchanged** (same patches, same compiled model).

## What was built

| Item | File |
|---|---|
| Muscle catalog: 28 muscles and 47 parts, each with its TA2 term, Gray 1918 page, origin, insertion and mapped actuators | `data/anatomy/muscle_catalog.yaml` |
| Innervation map: median, ulnar and radial nerves with 9 branches, and 16 sourced links | `data/anatomy/innervation.yaml` |
| Loader, lookups (nerve to muscles, muscle to nerves) and consistency checks | `simulation/anatomy_catalog.py` |
| Parameter table per actuator, each value with an evidence state | `simulation/anatomy_catalog.parameter_table` |
| Generated documents | `docs/ANATOMICAL_MUSCLE_CATALOG.md`, `docs/NERVE_INNERVATION_MAP.md` (`scripts/m1_generate_catalog_docs.py`) |
| Tests (11) | `tests/test_m1_catalog.py` |
| Glossary: 20 actuator names checked against TA2, changing from provisional to verified (decision 0.4 from P2) | `data/anatomy/glossary.yaml` |

## Sources

| Source | Used for | Licence |
|---|---|---|
| Terminologia Anatomica 2, FIPAT, version 2.07 (TA2 Viewer data) | Names and term numbers of muscles, nerves and branches | Terms cited |
| Gray, *Anatomy of the Human Body*, 20th edition, 1918 (Internet Archive scan, text md5 `84606cd4…`) | Origin, insertion, nerve, branch, spinal roots, one variation | Public domain (US) |
| Roy et al. 2016, *Muscle & Nerve* 54:36–47 (doi:10.1002/mus.24993) | Prevalence of two median-ulnar anastomoses | Facts cited; **abstract only** |
| OpenStax *Anatomy and Physiology 2e* | Listed for readers only; nothing taken | CC BY-NC-SA, with a clause against generative-AI ingestion |

## Coverage

| Part mapping | Count | Meaning |
|---|---:|---|
| direct | 28 | The actuator models the muscle, or its slip to one digit |
| head | 4 | FPB superficial and deep heads; adductor oblique and transverse heads |
| inferred by position | 12 | 4 lumbricals, 4 dorsal and 3 palmar interossei, and abductor digiti minimi. These are the combined `RI`, `LU_RB` and `UI_UB` actuators |
| not simulated | 3 | Palmaris brevis (moves no joint); flexor and opponens digiti minimi (missing from the model) |

**Mapping:** every one of the 44 model actuators maps to exactly one part (test).

**UI_UB5:** the source model calls it an ulnar interosseous. Gray 1918 (p. 465) states that the little finger has no such muscle, and that the abductor takes its place. It is therefore recorded as sitting where abductor digiti minimi acts, with the note that its path is not established as that muscle.

## Acceptance criteria (plan, M1)

| Criterion | Result |
|---|---|
| Every actuator maps to exactly one catalog entry | **PASS** (test) |
| Every catalog entry has a source or an explicit `unavailable` | **PASS** (test, and parameter evidence states) |
| IDs unique | **PASS** (muscle, part and TA2 ids) |
| Every nerve-to-muscle link has a source | **PASS.** Each has a Gray 1918 page and an extract |
| Existing tests still pass | **PASS:** 194 passed; ruff and mypy clean; upstream unchanged |

**M1 status: COMPLETE, with the limitations below.**

## Limitations

- **Modern cross-check not done.** The innervation map is the 1918 description. The planned modern source (StatPearls on NCBI Bookshelf) was behind a reCAPTCHA, which was not bypassed, and no open-access review was found.
- **Gray 1918 terms differ from modern ones.** The 1918 extracts keep the book's wording:
  - *volar interosseous branch*, matched to TA2's anterior interosseous nerve.
  - *deep radial nerve*, matched to the deep branch of the radial nerve.
  - *greater multangular*, which is the trapezium.

  These matches are made by name and branch structure.
- **Gray 1918 does not split flexor digitorum profundus** between the median and ulnar nerves by digit, so no split is recorded.
- **Gray 1918 does not name the recurrent branch of the median nerve** for the thenar muscles. The branch is listed from TA2 but is not linked to any muscle.
- **Anastomoses:** only the pooled prevalence was read (abstract), not their location or effect.
- **Parameters:**
  - Fibre length, PCSA and pennation exist only for the five thumb muscles from Mirakhorlo et al. 2016 (one specimen).
  - Mirakhorlo's table also has values for opponens pollicis and the hypothenar muscles. They are left for M2, where they can be checked properly.
- **OCR:** text was read from an OCR scan. Extracts were checked by eye against it, not against page images.
- **Bones and joints:** their names in the glossary remain provisional. TA2 can settle them later in the same way.

## Reproduction

```bash
.venv/Scripts/python.exe scripts/m1_generate_catalog_docs.py
```

```bash
.venv/Scripts/python.exe -m pytest tests/test_m1_catalog.py -v
```

## Next: M2

1. A document mapping the requested muscle equations to what MuJoCo computes.
2. Check Mirakhorlo et al. 2016 for usable points and PCSA for flexor and opponens digiti minimi (and abductor digiti minimi, if adding it beside `UI_UB5` is justified). Add only what checks out.
3. Evaluate separating the combined interossei.

**Waiting for approval.**
