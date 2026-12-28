# Neuromuscular Expansion: M0 Audit

- Date: 2026-11-07. Scope: the state of BioHand Twin `v0.1.0` before the neuromuscular expansion.
- Project goal (owner, 2026-11-07): an **educational tool** first, possibly a research paper later.
- Detailed evidence already exists, so this audit links to it rather than repeating it: `docs/P1_SCIENTIFIC_GAP_ANALYSIS.md`, `reports/P1`–`P8`, `reports/fixes/FIXES_REPORT.md`.

## 1. Current architecture

| Layer | State |
|---|---|
| Physics | MuJoCo 3.17.0. MyoHand fragment from MyoSim, pinned at `93b0ca8f`. Five patches are applied at build time (`data/patches/`); upstream files are never edited |
| Python | `simulation/`: loading, patches, kinematics, muscles, static optimization, inverse dynamics, tasks, session API. `biomechanics/`: frames and rigid-body maths |
| Telemetry | JSON Schema 1.1.0, CSV export, model fingerprint. **Offline only:** runs are recorded first, then played back |
| Viewer | Godot 4.7 playback viewer (`docs/VIEWER_UI.md`). **No live link** to the simulation, so muscles cannot be driven from the UI |
| Assets | Blender builds a local GLB from MoBL-ARMS-derived meshes. Non-commercial, never committed |
| Extension point | `simulation/extensions.py`: a `ControlPolicy` protocol. No AI is implemented |
| Tests | 183 tests; CI passes on Windows and Linux |

## 2. Model inventory (counted from the compiled model)

| Item | BioHand | Upstream MyoHand | Note |
|---|---:|---:|---|
| Bodies | 38 | 38 | Includes the world, a root and proximal arm scaffold |
| Joints = DoF | 23 | 23 | All hinges |
| Actuators (muscles) | 44 | 39 | Five thumb muscles added by `thumb_intrinsics_v1` |
| Tendons | 44 | 39 | One spatial tendon per actuator |
| Sites | 501 | 491 | Muscle path points |
| Wrap objects in paths | 324 | 315 | Cylinders and spheres |
| Geoms / meshes | 91 / 33 | 91 / 33 | 32 visual meshes |
| Sensors | 0 | 0 | Telemetry reads state directly |
| Equality constraints | 0 | 0 | Tasks add braces at run time |
| Contact pairs | 0 | 0 | Tasks add explicit pairs at run time |

## 3. Anatomical coverage

**Skeleton:**
- Represented: radius, ulna, 8 carpal bones, metacarpals I–V and all phalanges, as 18 motion units (`simulation/ui_contract.py`).
- **The 8 carpal bones and metacarpals II–V form one rigid block.** There is no separate radiocarpal or midcarpal motion, and no carpometacarpal motion for digits II–V.

**Joints:**

| Region | Joints |
|---|---|
| Forearm | Pronation-supination: 1 hinge |
| Wrist | Flexion and deviation: 2 hinges at one centre, not a two-row wrist |
| Thumb | CMC with 2 DoF, MCP and IP with 1 DoF each |
| Digits II–V | MCP with 2 DoF, PIP and DIP with 1 DoF each |

**Not represented:**
- Two-row wrist, sesamoids.
- Ligaments, capsules and volar plates, pulleys, and the extensor mechanism as a network.

Listed in `data/anatomy/glossary.yaml` under `not_represented`.

## 4. Muscle coverage against the requested list

| Requested | State |
|---|---|
| FDS, FDP (4 each), FPL, EDC (4), EIP, EDM, EPL, EPB, APL | Present, from MoBL-ARMS / 2nd-Hand |
| FCR, FCU, ECRL, ECRB, ECU, PL | Present |
| APB, FPB (2 heads), ADP (2 heads) | Present. Added from one cadaver specimen (Mirakhorlo et al. 2016) |
| Opponens pollicis | Present (`OP_r`). Its 180 N peak force is a source-model value, much larger than its PCSA suggests |
| Lumbricals, interossei | Present only as **combined actuators** per finger: `RI*` (radial interosseous), `LU_RB*` (lumbrical with radial band) and `UI_UB*` (ulnar interosseous with ulnar band). Not separated into dorsal and palmar interossei. Names are **unresolved** |
| Abductor, flexor and opponens digiti minimi | **Missing** |
| Palmaris brevis | **Missing.** It inserts into skin and moves no joint, so it can only be shown visually |

**Muscle model:**
- Every actuator is a MuJoCo `muscle` (dynamics type `muscle`, gain and bias type `muscle`). The activation time constants are 0.01 s and 0.04 s.
- MuJoCo already computes the active force-length, force-velocity and passive force-length curves.
- Tendons are inextensible, and there is no pennation. Curve parameters are generic and shared by all muscles; only peak force and length range differ (`docs/MUSCLE_MODEL.md`).

**Consequence for the expansion:** a Python Hill model, as written in the request, would apply muscle force a second time. A tendon-slack-length or elastic-tendon model would mean replacing the MuJoCo muscle, not adding to it.

## 5. Neural coverage

**None.**
- No nerves, branches or innervation data.
- No motor-unit model.
- No sensory or reflex model.
- Control is either open-loop activation or pose tracking with static optimization (`simulation/tasks.py`).

## 6. AI coverage

**None.**
- Four externally supplied ONNX models were audited on 2026-10-31 and not accepted. They map two activations or two forces, so they cannot represent 39 muscles.
- `ControlPolicy` is the only extension interface.

## 7. Validation state relevant to the expansion

**Moment arms:**
- Wrist against measured data: 8 of 12 within 2 SD, with the correct sign in 12 of 12.
- Index MCP against values derived from attachments: 10 of 12.
- Thumb, other intrinsics, forces, EMG and trajectories: **no measured validation**.

**Function:**
- Grip force is a proxy; its dependence on inertia comes from the contact model.
- Pinch force is small and fragile.

**Risk for any AI trained on simulation:** it would learn these errors. That is why the owner chose to use real data (section 9).

## 8. Integration risks

| Risk | Why it matters | Mitigation |
|---|---|---|
| Double muscle force | MuJoCo already applies the force-length, force-velocity and passive curves | The neural layer outputs **excitation** `u` in [0, 1] (MuJoCo `ctrl`) and nothing else. A mapping document states what MuJoCo computes |
| Double activation dynamics | MuJoCo's `muscle` dynamics already filter excitation into activation | The motor-unit and recruitment models produce excitation, not activation, or the actuator dynamics type is changed explicitly and documented |
| Feedback delay vs. 2 ms step | Reflex delays of tens of ms need buffers; closed loops can go unstable | Delay buffers in steps; tests for stability margins; safeguards |
| Single-specimen data | Mirakhorlo et al. 2016 is one specimen, scaled into a model built from other sources | Document the reconciliation (already done for the thumb), and keep each value's evidence label |
| Two-row wrist | Needs a published kinematic model; MoBL-ARMS has one, but MyoHand dropped it | Defer, or treat as a separate model change with its own validation |
| Connective tissue and 3D nerve paths | No source data for simulation geometry | Visual-only or schematic, and labelled so |
| Live control from Godot | No live link exists today | A separate milestone after the scientific layers |
| **Anatomy reference licence** | OpenStax is CC BY-NC-SA, has **no innervation column**, and forbids ingestion into generative AI without permission | Owner decision needed before M1 (plan, section 2) |
| Real data | The Ninapro calibrated kinematics are CC BY 4.0 (6.8 GB). EMG sets need their own licence check. Glove angles do not map one-to-one to model joints | Licence check per database; a documented joint mapping; enough disk space |
| Hardware | An ordinary laptop | Small models only; no Transformer |

## 9. Owner decisions (2026-11-07)

- **Goal:** an educational tool; possibly a research paper later.
- **Anatomy reference:** OpenStax. Its limits are listed in section 8.
- **AI:** may use real data.
- **Order:** scientific depth first, then live interaction.
- **Wording:** the phrase "research-grade" is not used.

## 10. Recommended sequence

See `docs/NEUROMUSCULAR_PLAN.md`. In short:
1. Anatomy and innervation catalog.
2. Muscle-model mapping, and the missing muscles that have a source.
3. Neural control layer.
4. Real-data pipeline.
5. AI baselines.
6. Live link and Godot workspaces.
7. Validation and release.
