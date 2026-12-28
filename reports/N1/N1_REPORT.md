# N1 — Nerve-Lesion Lessons: Report

> **Note, 2026-12-26:** This report describes reference model v1 (six patches, 2 ms steps) and is left as it was written. Reference model v2 is described in `reports/D4/D4_REPORT.md`. The lesion results were computed again and did not change.

- Date: 2026-11-17
- Plan: `docs/NEXT_RELEASE_PLAN.md`, N1 (written before the work).
- User guide: `docs/NERVE_LESIONS.md`.
- Evidence:
  - `reports/N1/lesion_capacity.json`: two runs gave identical files.
  - `reports/N1/test_run_output.txt`: 296 passed; ruff and mypy clean.
  - `reports/M6/live_lesion.png`

## 1. What was built

| Part | Content |
|---|---|
| `simulation/lesions.py` | **Lesion sets** from the Gray 1918 links, at the part level. A nerve matches all its branches; a branch only its own links. Muscles supplied by two nerves are shared, as two bounds ("keep" / "remove").<br>**Excitation masks.**<br>**Exact isometric torque capacity** per joint and direction |
| `neuromuscular/loop.py` | An optional excitation mask, applied last, after the safeguards. A mask of ones changes nothing (bit for bit) |
| `livelink/core.py` | New `set_lesion` command; the lesion in both modes; a `lesion` block with capacity in every frame; the targets in `hello`. Protocol 1, extended with optional fields; both schemas updated |
| Viewer | **Anatomy tab, "Nerve lesion":** target, shared setting, Apply, and a capacity list (weakest first, ties in joint order). Removed muscles drawn grey. The controls follow the server's state |
| `scripts/n1_nerve_lesions.py` | All 7 targets × 2 settings at the neutral posture (in `scripts/reproduce_all.py`) |
| `scripts/m6_live_screenshots.py` | Reproducible screenshots of all live workspaces. It replaces a scratch helper that had been lost |

## 2. Results (neutral posture; shared muscles kept)

| Lesion | Actuators removed | Joint directions below 10 % |
|---|---|---|
| Radial | 12 | Wrist extension; thumb extension (CMC, MP, IP); extension at finger MCP and DIP; **supination** |
| Radial, deep branch | 10 | As radial, except wrist extension (ECRL and ECRB are supplied by the radial nerve itself) and supination |
| Ulnar | 15 | Ulnar deviation of the index MCP |
| Median | 14 | Thumb IP flexion |
| Median, anterior interosseous | 2 | Thumb IP flexion |
| Median, common palmar digital | 2 (lumbricals 1–2) | none |
| Ulnar, deep branch | 9 | Ulnar deviation of the index MCP |

**With shared muscles removed** (flexor digitorum profundus):
- **ulnar:** also DIP flexion of all fingers;
- **median:** also PIP and DIP flexion of all fingers, and pronation.

## 3. Checks

| Check | Result |
|---|---|
| Lesion sets equal an independent reading of the YAML files, for all 14 cases | PASS |
| Part-level links | PASS: ulnar removes lumbricals 3–4, not 1–2; the median common palmar digital branches remove 1–2 |
| Capacity equals scipy linear programming (4 joints, both directions) | PASS (1e-9) |
| Masked actuators have exactly zero excitation in the neural loop, even with a rate limit; a mask of ones changes nothing | PASS |
| Live: lesion in muscle and neural modes, messages valid against the schema; reset keeps the lesion; "none" removes it | PASS |
| Viewer against a real server: targets listed, grey muscles, capacity text, controls in step, no "-0 %", lesion removed | PASS |

## 4. Found while building

- **Wrong expectation in a test:** a radial lesion leaves wrist flexion at 97.5 %, not 100 %. APL, supplied by the radial nerve, has a small wrist-flexion moment in this model. The test now states what is true.
- **Wrong statements in my first draft of the guide, corrected after checking against the evidence:**
  - the direction lost after an ulnar lesion was written as radial deviation, but it is ulnar deviation;
  - shared-muscle removal was said to remove ulnar PIP flexion; it removes DIP only.
- **Screenshot findings:** "-0 %" shown; the dropdown did not follow the server's state; ties in random order. All fixed.
- **A formatting bug** in the capacity text (operator precedence) was caught before it ran.

## 5. Limitations

- **Supination is lost entirely after a radial lesion because the supinator and biceps are not in the model.** The guide and the viewer text say so.
- **Torque capacity per joint direction is not dexterity.** Multi-joint functions such as thumb opposition are not measured.
- **Innervation is from Gray 1918, with no modern cross-check.** Variations, for example the median twig to lumbrical 3 and the Martin-Gruber anastomosis, are not modelled.
- **Only the motor effect in this model:** passive force stays; no atrophy, contracture, adaptation or sensory loss.
- **Results depend on the model's moment arms,** which are compared with measurement only at the wrist and index MCP.

**N1 status: COMPLETE, with the limitations above.**

## Next: N2

Licence and content audit of anatomical meshes (BodyParts3D, Z-Anatomy and alternatives). **No import before the owner's approval.** Waiting for approval.
