# Neuromuscular Expansion: Phased Plan

- Status: approved 2026-11-07 with reference option A. M1, M2 and M3 complete (`reports/M1/M1_REPORT.md`, `reports/M2/M2_REPORT.md`, `reports/M3/M3_REPORT.md`); M4 partial (kinematic range comparison done, `reports/M4/M4_REPORT.md`); its EMG part and M5 deferred to the next release by the owner (2026-11-08); M6 complete without the AI laboratory (`reports/M6/M6_REPORT.md`); M7 complete except the release, which waits for the owner (`reports/M7/M7_REPORT.md`).
- Based on: `docs/NEUROMUSCULAR_AUDIT.md`.
- Goal: an educational tool, written so that it could support a research paper later.
- Rules:
  - The project rules apply unchanged.
  - Each milestone ends with a report, passing tests and the owner's approval.
  - No milestone is marked complete while an acceptance criterion fails.

## 1. Changes from the original request

| Request | Change | Reason |
|---|---|---|
| Five separate M0 documents | One audit and this plan | Most of the material already exists in the P1–P8 reports |
| Hill model in Python | A mapping document only, unless the owner chooses to replace MuJoCo's muscle | MuJoCo already computes these curves, so a Python model would apply muscle force twice |
| AI trained on simulated data | AI trained on **real** data | The model is not validated, so AI trained on it would learn its errors (owner decision) |
| Two-row wrist, simulated connective tissue, 3D nerve paths | Deferred, or visual and schematic only | No source data |
| AI tasks D and E (anomalies, classifying our own tasks) | Dropped for now | On synthetic data they are trivial or could be mistaken for diagnosis |
| "research-grade" | Not used | Owner decision |

## 2. Decision needed before M1: the anatomy reference

**What OpenStax *Anatomy and Physiology 2e* covers (checked 2026-11-07):**
- Table 11.9 gives origin, insertion and action for the 10 intrinsic hand muscles.
- The forearm listing gives action and origin, but not insertion.
- **Neither gives innervation.**

**Licence:**
- OpenStax is **CC BY-NC-SA**. The share-alike clause would apply to any text adapted from it.
- The site also states that the book **may not be ingested into generative AI offerings without permission**. Building the catalog with an AI assistant reading the book is close to that line.

**Options:**

| Option | Names, origin, insertion | Innervation | Licence |
|---|---|---|---|
| **A (recommended)** | Terminologia Anatomica 2 (FIPAT) for names. OpenStax cited as the teaching reference, recording facts and page numbers, not copying text | Gray's Anatomy, 20th edition (1918, public domain), cross-checked against recent review articles. Variations from primary literature | Facts are not copyrightable; nothing is copied |
| B | OpenStax only | Not available, so the innervation map cannot be built | NC-SA, plus the AI clause |
| C | A modern licensed textbook chosen by the owner | Complete | Depends on the book |

**Note on Gray's 1918:** some of its names are dated, for example "extensor digitorum communis". The catalog would store the modern name and keep the old one as an alias.

## 3. Milestones

### M1: Anatomy and innervation catalog (data only, no physics change)

- **Catalog:** a versioned record per muscle in `data/anatomy/muscle_catalog.yaml`:
  - ID, names and aliases, and group.
  - Origin, insertion and actions.
  - Nerve, branch and spinal roots where the source gives them.
  - Associated joints, derived from the model's moment arms.
  - Parameters: peak force, PCSA, fibre length and pennation, each with an evidence state (`measured`, `literature`, `inherited from model`, `estimated`, `unavailable`), a source and a page.
  - Its MuJoCo actuator, or `not simulated`.
- **Innervation:** `data/anatomy/innervation.yaml` maps nerve to branch to muscle. It covers median, ulnar and radial nerves, the anterior and posterior interosseous nerves, the recurrent branch of the median nerve, and the deep branch of the ulnar nerve. Documented variations, such as Martin-Gruber and Riche-Cannieu anastomoses, are marked as variations with their sources.
- **Generated documents:** `docs/ANATOMICAL_MUSCLE_CATALOG.md` and `docs/NERVE_INNERVATION_MAP.md`, generated from the data.
- **Acceptance:**
  - Every actuator maps to exactly one catalog entry.
  - Every catalog entry has a source or an explicit `unavailable`.
  - IDs are unique.
  - Every nerve-to-muscle link has a source.
  - Tests check all of this, and the existing tests still pass.

### M2: Muscle-model mapping and missing muscles

- **`docs/MUSCLE_MODEL_EQUATIONS.md`:** maps the requested equations (Hill force, activation dynamics, torque = R(q)F) to what MuJoCo computes, with units, sources and code locations. It also states what is not modelled: tendon elasticity, pennation and fatigue.
- **Hypothenar muscles:** abductor, flexor and opponens digiti minimi, only if Mirakhorlo et al. 2016 gives usable points and PCSA. This is likely, but must be checked. The thumb method would be reused: mapped by rule, signs fixed in advance, and a 2x2 experiment.
- **Interossei:** separating the combined interossei into dorsal and palmar is evaluated, and done only if a source gives separate paths.
- **Palmaris brevis:** catalogued, but not simulated (it moves no joint).
- **Acceptance:**
  - No double force (a test checks that every actuator is a MuJoCo muscle and that Python applies no muscle force).
  - Signs fixed in advance are met.
  - No regression in the 8 tasks or the cross-platform tests.

### M3: Neural control layer (Python, on top of MuJoCo)

- **Commands:** one interface with excitation in [0, 1] per muscle. Sources: direct input, synergies, a motor-neuron pool, and later EMG and AI.
- **Motor-unit pool:** Fuglevand et al. 1993 recruitment and rate coding, as an optional fidelity level that outputs excitation. Parameters come from the paper, with evidence labels.
- **Sensory abstractions:** spindle-like length and velocity signals, a Golgi-like force signal, joint position and contact. Each has configurable delay (in steps), gain, noise and threshold.
- **Controllers:** open loop, PID baseline, synergy control and simplified reflexes. Every one is labelled as a computational abstraction.
- **Safeguards:** limits on excitation, rate and force, plus detection of joint-limit violations and divergence.
- **Acceptance:**
  - Feedback can be switched on and off.
  - An open-loop versus closed-loop comparison is reported.
  - A delay-sensitivity test is run.
  - All runs stay finite.
  - No change to MuJoCo force computation.

### M4: Real-data pipeline

- **Data:**
  - Ninapro calibrated kinematics (Jarque-Bou et al., CC BY 4.0, 6.8 GB).
  - The matching Ninapro EMG databases, **after their licence is checked**.
  - Data stays outside git, with a provenance manifest.
- **Joint mapping:** a documented mapping from CyberGlove angles to model joints, with the unmatched angles listed.
- **EMG processing:** the standard chain (filter, rectify, smooth, normalize) to excitation, with parameters from the cited literature.
- **First motion validation:** drive the model with measured EMG and compare its motion with the measured motion. Without fitting, this is the project's first trajectory comparison.
- **Acceptance:**
  - Licences are recorded.
  - Splits are made by subject or trial, never by frame.
  - The pipeline is reproducible.
  - The comparison is reported, whatever the result.
- **Owner decisions (2026-11-07), after the licence check (`docs/REAL_DATA_PIPELINE.md`):**
  - Kinematics (DB9, CC BY 4.0) first.
  - EMG waits until Ninapro confirms the licence of DB1 and DB2: DB2 states none, and DB1 shows CC BY-ND only in a hidden comment.
  - The first EMG comparison drives only the muscles under the two named electrodes (FDS, ED).
  - No data are downloaded locally. Download, processing and the M5 training run on Colab.
  - Until the EMG licence is answered, a joint-range comparison stands in for the comparison.

### M5: AI baselines on real data

- **Tasks:**
  - EMG to joint angles.
  - EMG to excitation, compared with static optimization. Not presented as the unique answer, because the inverse problem is non-unique.
- **Models:** a linear baseline, then MLP, GRU and TCN. Training uses PyTorch, with ONNX export for inference. AI stays separate from physics.
- **Acceptance:**
  - Held-out subjects are used, with no leakage.
  - Reported: per-joint errors, inference latency, model size and reproducibility metadata.
  - Predictions are always labelled as predictions.

### M6: Live link and Godot workspaces

- **Live link:** a Python simulation server streams telemetry to Godot and receives excitation commands. Godot runs no physics and no AI training.
- **Workspaces:**
  - Anatomy explorer: muscles, nerves (schematic) and innervation highlighting.
  - Muscle control studio: activation sliders, groups and force history.
  - Neural control studio.
  - AI laboratory showing measured, simulated and predicted values side by side.
- **Acceptance:**
  - All values shown come from runtime data.
  - Sources are visibly labelled.
  - Existing viewer tests still pass.

### M7: Validation, documentation and release

- **Validation report** covering anatomy, biomechanics, neuromuscular behaviour and AI.
- **Documents:**
  - `SCIENTIFIC_ASSUMPTIONS`, `DATASET_SCHEMA` and `AI_SYSTEM_DESIGN`.
  - A third-party licence audit for all new sources.
- **Release:** a new GitHub release after CI passes.

### M7 plan (written 2026-11-17, before the work)

| Step | Output | Check |
|---|---|---|
| 1 | Correctness fixes found while preparing: the live link uses `websockets` but the package does not declare it; `LIMITATIONS.md` describes the state before M1–M6 | Install metadata; documents match the reports |
| 2 | `docs/SCIENTIFIC_ASSUMPTIONS.md`: one register of every assumption, with its evidence class and the file that holds it | Test: every file named in the register exists |
| 3 | `docs/DATASET_SCHEMA.md`: every data format the project reads or writes | Test: every schema file named exists, and examples validate |
| 4 | AI system design: an update of `docs/AI_EXTENSION_INTERFACE.md` (AI is deferred, so this is design only, not a separate document) | — |
| 5 | Licence audit of every source added in M1–M6: `docs/THIRD_PARTY_NOTICES.md` and `docs/REFERENCES.md` | Test: every new source file names a licence |
| 6 | `reports/M7/VALIDATION_REPORT.md`, by layer (`docs/VALIDATION_PLAN.md`), with a status per claim | Numbers quoted from the evidence files; a test checks the key ones |
| 7 | Release preparation: version 0.2.0, release notes, citation file. **Committing, pushing and publishing wait for the owner's decision** | Full test suite, ruff, mypy |

## 4. Deferred

**To the next release (owner, 2026-11-08):**
- **M4, the real-data pipeline.**
  - Ready and kept: the licence audit, the joint mapping (with the file names seen in the data), the subject split, the pipeline code, its tests and the Colab notebook.
  - Done afterwards (2026-11-08, Colab run 4): the kinematic range comparison on all 77 subjects (`reports/M4/M4_REPORT.md`).
  - Not done: the EMG comparison.
  - The EMG comparison still waits for Ninapro's answer on the licence.
- **M5, the AI baselines:** they need M4's data.
- **The M6 "AI laboratory" workspace:** it needs M5.

**Deferred for lack of sources:**

- Two-row wrist and carpometacarpal motion of digits II–V: needs a published kinematic model and a model change.
- Simulated pulleys, extensor hood, ligaments and volar plates: no source data.
- 3D nerve paths: schematic only until a licensed anatomical dataset is chosen.
- Individual motor-unit simulation, fatigue, tendon elasticity and pennation: possible later, as explicit changes to the muscle model.
