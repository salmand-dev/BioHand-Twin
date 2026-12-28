# Release Notes

## 0.2.0 — pre-release (2026-12-28)

Decisions that shape this release: an educational tool first; anatomy names from Terminologia Anatomica 2
and anatomy facts from Gray 1918; AI only on real data; no "research-grade" wording; AI (M5) and the EMG part of
the real-data work (M4) deferred to the next release.

### Added
- **Anatomy catalog (M1):**
  - 28 muscles with TA2 names, Gray 1918 origin, insertion and page, and their mapping to the 45 actuators;
  - nerve supply with pages;
  - 33 actuator names verified.
- **Muscle model (M2):**
  - the equations MuJoCo computes, documented and verified at run time;
  - flexor digiti minimi brevis added (patch `hypothenar_v1`).
- **Neural control layer (M3):**
  - a motor-unit pool reproducing Potvin & Fuglevand 2017;
  - delayed, noisy sensor signals;
  - simplified reflexes;
  - open-loop, synergy and PID controllers;
  - safeguards.

  It sets excitation only.
- **Real data, partial (M4):**
  - licence audit;
  - Ninapro DB9 joint mapping;
  - subject split;
  - a Colab pipeline, and a joint-range comparison on 77 subjects.
- **Live link and workspaces (M6):**
  - a loopback-only simulation server;
  - Anatomy, Muscles and Neural workspaces in the viewer;
  - muscles drawn as tubes on the computed paths.
- **Nerve lesions (N1):** nerve and branch lesions as excitation masks.
- **Anatomical muscles and nerves (N2):** illustrative shapes in the viewer, built locally.
- **Uncertainty bands (N3):** published spreads between people applied to every task, drawn behind the joint curves.
- **Reference model v2 (D1–D4):** the fingers have published inertias and springs and damping measured in 23 people. The time step is 0.5 ms instead of 2 ms.
  - `pinch` has a posture criterion, a measured fingertip contact, a faster controller and a stricter friction setting (without a measured source). All 8 tasks pass.
  - The target of `pinch` moves gradually along a published curve, so the index finger no longer shoots to its joint limits (D5). The closing time is chosen, not measured. A slower one passed more of the varied runs, but not clearly enough on new draws (D6).
  - All runs, evidence and uncertainty bands were recorded again. Version 1 stays available as `REFERENCE_V1`.
- **Changes for users of the Python interface:**
  - one step is now 0.5 ms, so `session.step(n)` covers a quarter of the time it did;
  - `record()` takes its frames every 20 ms of simulated time;
  - the model fingerprint also covers springs, contact and solver settings and is rounded to 9 significant digits. It differs from 0.1.0 for the same model, and is now the same on Windows and Linux;
  - `NeuromuscularLoop` controllers take their update period in seconds.
- **Viewer tests:** they look for `godot` on PATH or in `BIOHAND_GODOT`, not in one fixed folder.
- **Documentation (M7):**
  - scientific assumptions register;
  - data formats;
  - AI design (deferred);
  - licence audit of every new source;
  - validation report.

### Known failures and caveats
- **Unchanged from 0.1.0:**
  - 4 of 12 wrist and 2 of 12 index moment-arm comparisons fail;
  - the inertias of the thumb, metacarpals and carpals are numerical floors.
- **`pinch` depends on numerical settings.** With MuJoCo's default friction it fails.
- **Neural layer:** illustrative gains. Delayed stretch reflexes amplify perturbations at higher gains. No comparison with human data.
- **Joint-range comparison:** it cannot separate model limits from glove error.
- **Motor-unit pool:** two details were identified by reproduction. One stated value of the article does not match its equations.
- **TA2 licence:** the wording is read through search, not yet confirmed from the primary PDF.

### Not verified
- Use of the live workspaces by a person.
- Real time on another computer.
- macOS.
- Building the viewer on a second machine.

## 0.1.0 — pre-release (2026-11-01)

Python tests pass from a clean install on Windows and Linux in CI.

### Included
- Build of the reference model: pinned MyoSim commit plus five explicit patches, with values validated against their sources or derivation rules.
- Kinematics, muscle inspection (moment arms, active/passive force), ablation, static optimization and inverse dynamics.
- Eight configured tasks with numerical criteria and full telemetry.
- Python session API, CLI and versioned telemetry schema 1.1.0.
- Godot 4 playback viewer: layers, bone and muscle selection with filters, view presets, joint plot with seeking, keyboard control, task caveats and validity warnings (`docs/VIEWER_UI.md`).
- Validation against published moment-arm data, sensitivity analysis, and reports for every phase.

### Known failures and caveats
- 4 of 12 measured wrist moment-arm comparisons and 2 of 12 index comparisons fall outside their criteria. An optional tuned patch exists; it is a fit, not validation.
- `pinch` passes at about 0.8 N and is fragile. `rest_neutral` passes at 4 s and fails at the original 2 s.
- The P5 claim that pinch failed because of the missing muscles was wrong; see `reports/fixes/FIXES_REPORT.md`.

### Not verified
- Building the 3D file and running the viewer on a second machine; macOS.
- Use of the viewer by a person (it was exercised with real input through desktop automation).
- Forces, timing, EMG and trajectories against measured data.

See [LIMITATIONS.md](LIMITATIONS.md).
