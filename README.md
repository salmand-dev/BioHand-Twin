# BioHand Twin

A musculoskeletal simulation and 3D viewer of the human right hand, wrist and forearm, for **non-commercial research and education**.

> **Not a medical device.** It is a generic model, not patient-specific, and it is not clinically validated. Outputs are model estimates. Read [the limitations](docs/LIMITATIONS.md) before using any result.

[![tests](https://github.com/salmand-dev/BioHand-Twin/actions/workflows/ci.yml/badge.svg)](https://github.com/salmand-dev/BioHand-Twin/actions/workflows/ci.yml)

<img src="docs/media/biohand_demo.gif" width="380" alt="Bones, muscles and nerves of the simulated hand, a closing hand, the wrist with and without its radial nerve, a pinch, and 400 varied pinches">

*Simulated with version 0.2.0 and drawn by the viewer; only the camera, the slow motion and the captions were added. Bones: MoBL-ARMS-derived geometry (non-commercial). Muscle shapes: BodyParts3D, © The Database Center for Life Science, CC BY 4.0. Nerves: Z-Anatomy, CC BY-SA 4.0. The shapes are modified and illustrative, and none of them is stored in this repository.*

## What it does

- Simulates the hand with **MuJoCo** (23 joints, 45 muscle actuators: 39 from MyoHand, 6 added from published cadaver data), the only physics in the project.
- Adds an optional [neural control layer](docs/NEURAL_CONTROL.md): a motor-unit pool, delayed and noisy sensor signals, simplified reflexes and controllers. All of them are computational abstractions that set excitation only.
- Runs repeatable tasks from configuration files and records joint angles, activations, muscle forces, tendon lengths and contact forces, with units and provenance.
- Plays recorded runs, or a live simulation over a local link, in a **Godot 4** [viewer](docs/VIEWER_UI.md) with selectable bones and muscles, activation bars, a joint plot, keyboard control, validity warnings, and anatomy, muscle and neural workspaces. The viewer contains no physics.
- Reports what the model does *not* contain, in the documents and in the viewer.

## Architecture

```text
MyoSim (pinned, not bundled) + BioHand patches (data/patches/)
        |
   MuJoCo model  --->  Python: simulation/, biomechanics/, scripts/
                          |  telemetry JSON/CSV (schemas/)
                          v
   Blender (local GLB) --> Godot viewer (visualisation only)
```

See [ARCHITECTURE.md](docs/ARCHITECTURE.md) and [COORDINATE_SYSTEM.md](docs/COORDINATE_SYSTEM.md).

## Quick start (Windows)

Full steps, including the viewer: [INSTALL_WINDOWS.md](docs/INSTALL_WINDOWS.md).

```bash
py -3.11 -m venv .venv
```

```bash
.venv/Scripts/python.exe -m pip install -r requirements-lock.txt
```

```bash
.venv/Scripts/python.exe -m pip install --no-deps -e .
```

```bash
git clone https://github.com/MyoHub/myo_sim.git third_party/myo_sim
```

```bash
git -C third_party/myo_sim checkout 93b0ca8f4ec90c9899ee7f05fee561e9911da91b
```

```bash
.venv/Scripts/python.exe -m pytest -v
```

Use the API:

```python
from simulation.api import BioHandSession

session = BioHandSession()
session.reset({"mcp2_flexion_r": 0.5})          # radians, range-checked
session.set_controls({"FDP2_r": 0.4})           # excitation 0..1
session.step(1000)                              # 0.5 s, at 0.5 ms per step
frame = session.frame()                         # valid against schemas/telemetry_frame.schema.json
```

**The 3D viewer needs a local build,** because its bone geometry is non-commercial and not in this repository. Follow [INSTALL_WINDOWS.md](docs/INSTALL_WINDOWS.md), section 5. The muscle and nerve shapes of the animation above are a further, optional step (section 6).

Or the command line: `scripts/biohand.py list-tasks | inventory | run-task <id> | live`.

**Live mode:** `scripts/biohand.py live` starts a simulation server on this computer only. In the viewer, choose *Live* to set muscle excitations, to try the wrist controller with delay, reflex and motor-unit pool, to explore muscles and their nerve supply, and to remove a nerve and see which movements this model loses ([NERVE_LESIONS.md](docs/NERVE_LESIONS.md)). See [LIVE_LINK.md](docs/LIVE_LINK.md). Tasks and what they show: [DEMO_SCENARIOS.md](docs/DEMO_SCENARIOS.md).

## The model

MyoHand from [MyoSim](https://github.com/MyoHub/myo_sim), pinned to commit `93b0ca8f`, plus eight documented patches applied at build time. Upstream files are never edited.

| Patch | What it changes | Basis | Status |
|---|---|---|---|
| `wrist_rom_v1` | Wrist flexion ±70°; deviation 25° ulnar / 10° radial | MoBL-ARMS source values | provisional |
| `muscle_fixes_v1` | EDC5 force; RI2 path; `lengthrange` of 8 muscles | Source value; consistency with sibling muscles; MuJoCo's definition | provisional |
| `limit_stiffness_v1` | Joint-limit stiffness | Numerical setting, not physiology | provisional |
| `thumb_intrinsics_v1` | Adds APB, FPB (2 heads), ADP (2 heads) | One cadaver specimen (Mirakhorlo et al. 2016), mapped by rule; force = PCSA × specific tension | provisional |
| `hypothenar_v1` | Adds flexor digiti minimi brevis | Same specimen; decided by rules fixed before the run | provisional |
| `passive_stiffness_v1` | Joint springs | Measured for wrist and forearm; **assumed** for the thumb. Its finger values are replaced by the next patch | provisional |
| `finger_dynamics_v2` | Finger inertias, joint springs and damping | Inertias of a published model; springs and damping measured in 23 people; armature is a numerical setting | provisional |
| `finger_timestep_v1` | Time step of 0.5 ms | Numerical setting that the light fingers need | provisional |

The last two were adopted on 2026-12-26 ([D4 report](reports/D4/D4_REPORT.md)). The model without them is called *reference model v1* and stays available as `REFERENCE_V1` in `simulation/patches.py`.

Two patches are optional and off by default:
- `moment_arm_calibration_v1` is **tuned** to the validation data, so it is not validation.
- `finger_dynamics_v1` is the incomplete predecessor of `finger_dynamics_v2`, kept for the record ([D1 report](reports/D1/D1_REPORT.md)).

## What the evidence shows

Results from [the phase reports](docs/PHASE_LOG.md):

- **Verified as software:** forward kinematics matches an independent implementation; inverse dynamics matches forward dynamics; tasks repeat bit for bit; viewer poses match MuJoCo.
- **Compared with published data** ([P8 report](reports/P8/P8_REPORT.md)): wrist moment arms have the right sign for 12 of 12 measured values, but only 8 of 12 are within 2 SD, and most are overestimated. Index MCP values agree in 10 of 12 comparisons.
- **Tasks:** all 8 pass their numerical criteria, with caveats. `pinch` holds about 1.1 N with the index finger within 9° of its target, but only with a friction setting that no source supports; with MuJoCo's default friction it fails. With published spreads of stiffness, damping and strength between people, it passes in 96 % of the runs ([N3 report](reports/N3/N3_REPORT.md)). Its closing time is chosen, not measured ([D5 report](reports/D5/D5_REPORT.md)). `rest_neutral` passes at 4 s and fails at the original 2 s. See the [D4 report](reports/D4/D4_REPORT.md) and [the fixes report](reports/fixes/FIXES_REPORT.md).
- **Not validated:** forces, timing, EMG and motion trajectories. See the status below.

## Repository map

- `simulation/`: model loading, patches, kinematics, muscles, tasks, API, extension point.
- `biomechanics/`: coordinate frames and rigid-body math.
- `realdata/`, `notebooks/`: real-data pipeline (Ninapro), run on Colab. No datasets in the repository ([REAL_DATA_PIPELINE.md](docs/REAL_DATA_PIPELINE.md)).
- `neuromuscular/`: neural control layer (motor units, sensors, reflexes, controllers, safeguards). It writes excitation only.
- `data/`: glossary, patches, task configurations, validation references, provenance.
- `schemas/`: versioned telemetry format.
- `scripts/`: audits, evidence generation (`reproduce_all.py`) and the CLI.
- `godot_app/`: viewer. `blender/`: asset pipeline and visual-to-physics mapping.
- `docs/`: specifications and analysis. `reports/`: evidence per phase. `tests/`: test suite.
- `third_party/`, `build/`, `godot_app/local_assets/` (gitignored): upstream models and local builds, never committed.

## Status

Version 0.2.0 (pre-release, 2026-12-28) adds the anatomy catalog, the neural control layer, nerve lesions, illustrative muscle and nerve shapes, uncertainty bands, measured finger stiffness and damping, a partial real-data pipeline and the live link with workspaces; see [RELEASE_NOTES.md](docs/RELEASE_NOTES.md) and the [validation report](reports/M7/VALIDATION_REPORT.md). CI runs the tests from a clean install on Windows and Linux. The 3D viewer is only tested on one Windows machine. Contributions: [CONTRIBUTING.md](CONTRIBUTING.md).

## Licence and required citations

- BioHand's own code is under the [MIT licence](LICENSE).
- **That licence does not cover the model data.** MyoHand is derived from the **MoBL-ARMS** model, which is licensed for **non-commercial use only**. Commercial use needs a commercial licence from its owners. No MyoSim or SimTK file is included here. See [the licence report](docs/P1_LICENSE_AND_PROVENANCE.md) and [third-party notices](docs/THIRD_PARTY_NOTICES.md).
- Publications using this software with the model **must cite** Saul et al. 2015 and McFarland et al. 2019 (MoBL-ARMS licence terms). See [CITATION.cff](CITATION.cff) and [REFERENCES.md](docs/REFERENCES.md).
