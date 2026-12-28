# M7 — Validation, Documentation and Release Preparation: Report

- Date: 2026-11-17
- Plan: `docs/NEUROMUSCULAR_PLAN.md`, M7. The step plan, written before the work, is in the "M7 plan" section.
- Evidence: `reports/M7/test_run_output.txt`: 278 passed; ruff and mypy clean; upstream MyoSim unchanged.

## 1. What was done

| Step | Output |
|---|---|
| Correctness fixes found while preparing | • `websockets` is now a declared dependency; the live link used it without declaring it.<br>• `docs/LIMITATIONS.md` rewritten: it still described the state before M1–M6 (e.g. "all hypothenar muscles missing", "no anatomy reference chosen", "playback-only viewer").<br>• A schema for the server's messages (`schemas/live_message.schema.json`), so both directions of the live link are defined and tested |
| Assumptions | `docs/SCIENTIFIC_ASSUMPTIONS.md`: 39 assumptions, each with one of 8 evidence classes and the file that holds it |
| Data formats | `docs/DATASET_SCHEMA.md` |
| AI design | `docs/AI_EXTENSION_INTERFACE.md`, updated. It serves as the AI system design (AI is deferred; design only) |
| Licence audit | `docs/THIRD_PARTY_NOTICES.md`: 9 new rows. `docs/REFERENCES.md`: 11 new references |
| Validation report | `reports/M7/VALIDATION_REPORT.md`: by layer, with a strict status per claim |
| Release preparation | Version 0.2.0 (`pyproject.toml`, `CITATION.cff`), `docs/RELEASE_NOTES.md`, `README.md` status |
| Proposals | `docs/NEXT_RELEASE_PROPOSALS.md` (owner request) |
| Tests | `tests/test_m7_docs.py` checks that:<br>• every file named in the assumptions, data-format and validation documents exists;<br>• the assumption classes and IDs are valid;<br>• the key numbers in the validation report equal those in the evidence files;<br>• every source record names a licence.<br>`tests/test_m6_livelink.py` now validates every server message type |

## 2. Findings of the licence audit

- **Terminologia Anatomica 2 had no licence recorded** (M1 recorded only where the names were read).
  - FIPAT's documents state CC BY-ND 4.0 for the publication, and their Part 2 states that individual terms are in the public domain.
  - Our use (individual terms and numbers, unaltered, with attribution) is allowed under either statement.
  - **Open:** these statements were read through a web search. The primary PDF was fetched (md5 recorded) but its text could not be extracted without installing a PDF library. FIPAT's web page did not load.
- **All other new sources have licences recorded** at retrieval, and the tests now enforce this.
- **Ninapro EMG is not used.** The DB2 licence is unstated, and Ninapro has not answered yet.

## 3. Acceptance criteria (plan, M7)

| Criterion | Result |
|---|---|
| Validation report covering anatomy, biomechanics, neuromuscular behaviour and AI | **PASS for the first three.** AI is deferred, which the report states |
| `SCIENTIFIC_ASSUMPTIONS`, `DATASET_SCHEMA`, `AI_SYSTEM_DESIGN` | **PASS.** The AI design is a section of the existing AI document rather than a new file |
| Licence audit of all new sources | **PASS, with one item open:** TA2 wording to confirm from the primary file |
| A new GitHub release after CI passes | Done on 2026-12-28, after this report. At its date: **NOT DONE: waits for the owner.** Committing, pushing and publishing are the owner's decisions. Nothing has been committed or pushed |

**M7 status: COMPLETE except the release itself,** which waits for the owner.

## 4. Open items before publishing 0.2.0

1. **The owner's decisions:**
   - commit the work of M1–M7 (114 changed or new entries in `git status`, uncommitted);
   - push;
   - tag and publish 0.2.0 as a pre-release.
2. **CI:** must pass on the pushed commit. Locally, the full suite passes, but `websockets` and the version change have not yet run in CI.
3. **Local package metadata:** still reports 0.1.0. Reinstalling needs the small build package `wheel`. It was not downloaded, to keep the installation unchanged. CI installs fresh.
4. **TA2 licence wording:** confirm from the primary file.
5. **Recommended before publishing:** a short session with a real user of the live workspaces (proposal 9).
