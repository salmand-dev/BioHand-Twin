# Phase Log

| Phase | Status | Evidence / report | Notes |
|---|---|---|---|
| P0 | Complete (2026-10-31) | `reports/P0/P0_ENVIRONMENT_AUDIT.md`, `reports/P0/environment_audit.json`, `requirements-lock.txt` | All ROADMAP P0 criteria met. Godot open check was headless only. Open: no git repo, no CI |
| P1 | Complete (2026-10-31) | `reports/P1/P1_REFERENCE_MODEL_AUDIT.md`, `data/model_inventory.json`, `data/reference_osim_inventory.json`, `reports/P1/osim_vs_myohand.json`, `docs/P1_LICENSE_AND_PROVENANCE.md`, `docs/P1_SCIENTIFIC_GAP_ANALYSIS.md`, `reports/P1/test_run_output.txt` | Licences verified (MoBL-ARMS: non-commercial BSD-3; 2nd-Hand: MIT). Traceability to OpenSim sources done. Intended use: non-commercial (research/education). Limitations documented in the gap analysis |
| P2 | Complete (2026-10-31) | `reports/P2/P2_REPORT.md`, `reports/P2/test_run_output.txt`, `data/anatomy/glossary.yaml`, generated `docs/{JOINTS_AND_DOF,MUSCLE_MODEL,ANATOMICAL_MAPPING,COORDINATE_SYSTEM}.md`, `blender/visual_to_physics_mapping.csv` | 53/53 tests. Names mostly provisional (anatomy reference pending); joint semantics checked at qpos0 only; no git repo |
| P3 | Complete (2026-10-31) | `reports/P3/P3_REPORT.md`, `reports/P3/test_run_output.txt`, `reports/P3/*.json`, `reports/P3/fingertip_trajectories.csv`, `data/patches/wrist_rom_v1.yaml` | Owner chose option B: wrist patch restores MoBL ranges (provisional until P4). Residual: deviation ROM below ADL (source value). New: T11 lengthrange anomalies (RI5, FDP5, FDS4) |
| P4 | Complete (2026-10-31) | `reports/P4/P4_REPORT.md`, `reports/P4/test_run_output.txt`, `reports/P4/*.json`, `docs/MUSCLE_MODEL.md` | 39/39 isolated-activation directions correct; ablation API; 6 non-functional muscles (T11′), RI2 path break, wrist muscle-path validity envelope ±45°/−10…+10° |
| P5 | Complete (2026-10-31) | `reports/P5/P5_REPORT.md`, `reports/P5/p5_tasks_summary.json`, `reports/P5/tasks/*`, `reports/P5/test_run_output.txt` | Limit stiffness repaired (38° → 1.5°). 8 configured tasks: 6 pass, 2 fail for documented model reasons (pinch not actuatable — M1; rest droop — J3). Inverse dynamics consistent (7.5e-15); static optimization verified |
| P6 | Complete (2026-10-31) | `reports/P6/P6_REPORT.md`, `reports/P6/reproducibility.json`, `schemas/*.schema.json`, `reports/P6/test_run_output.txt` | Session API + CLI; schema v1.0.0 (1.1.0 since P7); all 8 tasks reproduce bitwise; API = runner bitwise; cross-platform not tested |
| P7 | Complete (2026-11-01) | `reports/P7/P7_REPORT.md`, `reports/P7/viewer_check_output.txt`, `reports/P7/viewer_power_grip.png`, `tests/test_p7_viewer.py` | Pose match ≤ 1.2e-7 m; no physics nodes; playback only; no hands-on use yet |
| P8 | Complete (2026-11-01) | `reports/P8/P8_REPORT.md`, `reports/P8/*.json`, `reports/P8/clean_install_output.txt` | All references compared, failures reported: wrist 8/12, index 10/12. No force validation possible. Criteria are about reporting, not about the model passing |
| Fixes | Done 2026-11-01, with caveats | `reports/fixes/FIXES_REPORT.md` | 2 new patches; 8 of 8 tasks pass with caveats; P5 causal claim corrected; moment-arm validation unchanged (8/12, 10/12); grip inertia effect traced to contact softness; viewer used with real input, 4 defects addressed; other OS still untested |
| UI | Done 2026-11-01 | `docs/VIEWER_UI.md`, `tests/test_p7_viewer.py`, `reports/P7/viewer_pinch.png` | Viewer redesigned; no person has used it; no screen-reader test |
| M0 | Done (2026-11-07) | `docs/NEUROMUSCULAR_AUDIT.md`, `docs/NEUROMUSCULAR_PLAN.md` | Audit and plan; owner chose reference option A |
| M1 | Complete (2026-11-07), with limitations | `reports/M1/M1_REPORT.md`, `docs/ANATOMICAL_MUSCLE_CATALOG.md`, `docs/NERVE_INNERVATION_MAP.md` | 28 muscles, 47 parts, all 44 actuators mapped; innervation from Gray 1918 with pages; modern cross-check not done; no physics change |
| M2 | Complete (2026-11-07), with limitations | `reports/M2/M2_REPORT.md`, `docs/MUSCLE_MODEL_EQUATIONS.md` | Equations matched to MuJoCo 3.17 (runtime-verified); FDM added (Table 7 labels corrected by rule); ADM represented by UI_UB5 (marginal); ODM not added (crosses no joint); interossei not separated |
| M3 | Complete (2026-11-07), with limitations | `reports/M3/M3_REPORT.md`, `docs/NEURAL_CONTROL.md`, `reports/M3/neural_experiments.json` | Neural layer writes excitation only (tested); motor-unit pool reproduces Potvin & Fuglevand 2017 (2216 units; unstated details identified by reproduction, one discrepancy kept); closed loop beats open loop on 3 plants; tracking degrades with delay, sustained oscillation from about 50 ms; delayed stretch reflex amplifies perturbations at higher gains; all gains illustrative. Open points deferred by the owner (M3 report, section 5a) |
| M4 | **Partial; remainder deferred to the next release** (owner, 2026-11-08) | `reports/M4/M4_REPORT.md`, `docs/REAL_DATA_PIPELINE.md`, `reports/M4/db9_kinematics_summary.json` | Licences checked; subject split; kinematic range comparison on all 77 DB9 subjects (Colab, run 4): units are degrees, inferred abduction labels supported, many glove values physically impossible (e.g. DIP), so 'outside the model range' cannot separate model limits from glove error. Two check faults found and fixed after the run. EMG comparison not done; waits for Ninapro |
| M5 | Deferred to the next release | — | Needs M4's data |
| M6 | Complete (2026-11-08), without the AI laboratory (deferred with M5) | `reports/M6/M6_REPORT.md`, `docs/LIVE_LINK.md`, `reports/M6/live_*.png` | Loopback-only live link (protocol 1); muscle mode equals mj_step and neural mode equals the M3 loop bit for bit; anatomy, muscle and neural workspaces in Godot, checked headless against a real server; a viewer crash and a wrong nerve highlight found and fixed; no person has used it yet |
| M7 | Complete except the release (2026-11-17); the release waits for the owner | `reports/M7/M7_REPORT.md`, `reports/M7/VALIDATION_REPORT.md`, `docs/SCIENTIFIC_ASSUMPTIONS.md`, `docs/DATASET_SCHEMA.md` | Validation report by layer with strict statuses; 39 assumptions classed; data formats; AI design (deferred); licence audit (TA2 licence was missing: recorded, wording to confirm); websockets dependency and outdated LIMITATIONS fixed; version 0.2.0 prepared; nothing committed or pushed |
| N1 | Complete (2026-11-17), with limitations | `reports/N1/N1_REPORT.md`, `docs/NERVE_LESIONS.md`, `reports/N1/lesion_capacity.json` | Nerve and branch lesions as excitation masks from the Gray 1918 links; shared muscles as two bounds; exact torque capacity (checked against linear programming); live and viewer lesion controls checked headless; radial lesion removes supination only because the supinator and biceps are absent |
| N2 | Complete (2026-12-25), with limitations; approved by the owner (2026-12-25) | `reports/N2/N2_STEP1_REPORT.md`, `reports/N2/N2_STEP2_REPORT.md`, `reports/N2/fit_report.json`, `reports/N2/nerve_fit_report.json`, `reports/N2/viewer_checks.json`, `data/sources/anatomical_meshes_audit.yaml` | Illustrative only; nothing enters the physics. 26 BodyParts3D muscles as bellies with tendons on the computed paths, and 21 Z-Anatomy nerve objects carried by the bones. Source pose estimated for forearm, wrist, fingers and thumb; nerves, not used in that estimate, came within 3.9 mm of the digits (11.9 mm before). Bone RMS 3.3 mm forearm, 1.6 mm hand. GDScript equals Python; at most 0.03 % of pixels differ between shader and reference. Flexor pollicis brevis is a mirror image. Natural colours and belly widening are display rules |
| N3 | Complete (2026-12-25), with limitations; approved by the owner (2026-12-26) | `reports/N3/v1/N3_REPORT.md`, `data/experiments/uncertainty_v1.yaml`, `data/sources/holzbaur2007_muscle_pcsa.yaml`, `reports/N3/v1/uncertainty_summary.json` | 22 published spreads varied (rules fixed before the first run), 400 runs for each of 8 tasks, no failed run; 183 of 184 joint bands converged, the other is not shown. Body size is the main driver. Pinch meets its criterion in only 67 % of the runs. Bands leave out everything without a published spread: not a confidence interval of a real hand. **Version 2 (2026-12-27)** for reference model v2: `reports/N3/N3_REPORT.md`, 53 spreads, pinch 92 %; the pinch again on 2026-12-28 (D5): 96 % |
| D1 | Study complete (2026-12-26); patch replaced by the one of D2 | `reports/D1/D1_REPORT.md`, `data/experiments/finger_dynamics_v1.yaml`, `data/sources/hand_segment_dynamics.yaml`, `data/patches/finger_dynamics_v1.yaml` | Published phalanx inertias and finger joint damping replace a numerical floor and an unsourced constant. Fingers close 29 to 42 % sooner. Pinch falls from 67 % to 37 % of 400 runs, and the resting hand no longer settles in 4 s, so by the rules fixed in advance the patch is not in the reference model. The damping values, first read through two citations, were confirmed in D2 |
| D2 | Study complete (2026-12-26); followed by D3; patch adopted in D4 | `reports/D2/D2_REPORT.md`, `data/experiments/finger_dynamics_v2.yaml`, `data/experiments/pinch_control_v1.yaml`, `data/sources/finger_passive_dynamics.yaml`, `data/sources/fingertip_pulp.yaml`, `data/patches/finger_dynamics_v2.yaml`, `simulation/contact.py` | Measured stiffness and damping for all 16 finger joints (23 people) and a measured fingertip force law. The resting hand settles again. Pinch fails in all 400 runs because the task's controller becomes unstable; a gentler controller meets the force criterion in 95 %, but the index finger collapses in 307 of 400. The 1 ms step is too coarse for `hand_closing` (0.5 ms is enough). Two rules were changed after the first results (report, section 6). One statement of D1 about contact stiffness corrected |
| D3 | Study complete (2026-12-26); cause found, posture criterion added, step set; approved by the owner and adopted in D4 | `reports/D3/D3_REPORT.md`, `data/experiments/finger_collapse_v1.yaml`, `data/patches/finger_timestep_v1.yaml`, `data/sources/muscle_short_range_stiffness.yaml`, `simulation/stability.py`, `reports/D3/finger_collapse.json`, `reports/D3/pinch_study.json` | The pressed finger buckles within 20 to 31 ms. Soft friction lets the fingertip creep, the controller is slow, and its optimizer drops small torques. With all three changed, force and posture are met in 76 to 100 % of 100 runs, depending on the friction setting; before in 0 of 400. **`pinch` now has a posture criterion and the reference model fails it: 7 of 8 tasks pass.** Euler at 0.5 ms is within 0.52° of 0.25 ms in tasks without contact |
| D4 | Complete (2026-12-27), with limitations; approved by the owner (2026-12-28) | `reports/D4/D4_REPORT.md`, `data/experiments/reference_model_v2.yaml`, `reports/D4/acceptance.json` | Reference model v2: measured finger values, 0.5 ms step, new pinch. All four acceptance rules met; 8 of 8 tasks pass, pinch in 92 % of the varied runs. The pinch needs a friction setting without a source and starts with a jerk. Not a validation |
| D5 | Complete (2026-12-28), with limitations; published in 0.2.0 | `reports/D5/D5_REPORT.md`, `data/experiments/pinch_start_v1.yaml`, `data/sources/finger_grasp_trajectory.yaml`, `reports/D5/pinch_start.json` | The target of `pinch` moves along a published curve instead of jumping. The index finger no longer reaches its limits; 96 % of the varied runs pass (D4: 92 %). The closing time of 0.5 s is chosen, not measured; 0.75 s did better in 100 runs and was tested in D6. The viewer now also checks the task settings of a band |
| D6 | Study complete (2026-12-28); 0.75 s not adopted | `reports/D6/D6_REPORT.md`, `data/experiments/pinch_start_v2.yaml`, `reports/D6/pinch_time.json` | A closing time of 0.75 s passes 398 of 400 varied runs, 0.5 s passes 383. On the 300 draws not used before it repaired 6 runs and lost 1 (p = 0.0625, limit 0.05), so the rule fixed in advance keeps 0.5 s. No task, band or recording changed |
| P9 | **Pre-release published — not fully complete** | `reports/P9/P9_REPORT.md`, `README.md`, `docs/INSTALL_WINDOWS.md`, `docs/DEMO_SCENARIOS.md`, `docs/LIMITATIONS.md`, `docs/RELEASE_NOTES.md`, `CITATION.cff` | Pre-release `v0.1.0` published; Python tests pass in CI on Windows and Linux. Open: viewer install on a second machine |

## 2026-10-31 — P0 + P1 session
- Created `.venv` (Python 3.11.4) and pinned `mujoco==3.17.0`.
- Cloned MyoSim at `93b0ca8f` into gitignored `third_party/`.
- Found that MyoHand is now built at runtime by pruning MyoArm. The static XML was removed upstream in 0.2.0.
- Added `simulation/myosim_source.py` (pinned and verified loader), `simulation/inventory.py`, `scripts/p0_environment_audit.py`, `scripts/p1_model_audit.py`, and unit and integration tests.
- No upstream file has been modified or copied into the project.

## 2026-10-31 — P1 licence + source traceability
- Owner supplied the SimTK archives (MoBL-ARMS bimanual, 2nd-Hand) and the licence texts. They were extracted into gitignored `third_party/simtk_*`, and the licence texts archived in `data/provenance/licenses/`.
- Added `scripts/p1_osim_inventory.py` and `tests/test_osim_sources.py`.
- Findings:
  - MyoHand extrinsic forces come from MoBL-ARMS;
  - the EDC5 force is +100 N versus the source;
  - the intrinsic muscle parameters in the source are placeholders;
  - wrist flexion range was narrowed from ±70° to ±45°;
  - the two-row wrist and the moving via-points of the source were removed.
- Separately: four ONNX models were audited and not accepted (audit not published).

## 2026-10-31 — P1 closed
- The owner declared the intended use as non-commercial (research and education), which satisfies the MoBL-ARMS terms.
- All P1 acceptance criteria are met. 23/23 tests pass.

## 2026-10-31 — P2
- Rigid segments, glossary, naming, frames, kinematic semantics and UI contract implemented.
- P2 docs are now generated, with a drift test.
- Local visual pipeline: MuJoCo → Blender → GLB → Godot, verified end to end (≤ 1.4 µm).
- New findings:
  - thumb "flexion" joints are positive-extension;
  - MCP "abduction" is positive-radial for all digits;
  - 27/38 bodies have their inertial centre at the joint origin.

## 2026-10-31 — P3
- Kinematics API and an independent FK cross-check (1e-15) are implemented. Sweeps, a penetration check, a ROM comparison and a limit-compliance test were run.
- Findings:
  - T10: wrist deviation sign inverted vs MoBL-ARMS;
  - J1′: wrist ROM below ADL (Ryu 1991);
  - J5′: soft limits overrun by up to 38° under maximal agonist torque;
  - C3: adjacent finger proxies overlap.
- Correction to the P2 note: the deviation range is numerically inherited, but its meaning is inverted.
- Option B was applied with patch `wrist_rom_v1`:
  - the values are derived and validated from the MoBL-ARMS source;
  - the model is stable, and the patch puts no new muscle outside the active window;
  - finding T11 (RI5, FDP5, FDS4 `lengthrange`) is pre-existing and recorded.

  P3 is closed with documented residuals.

## 2026-10-31 — P4
- Added `simulation/muscles.py`: moment arms (r = −dL/dq), muscle state with MuJoCo's own active/passive split, and ablation.
- Added the muscle-path validity envelope to the wrist patch.
- Findings:
  - T11′: six non-functional muscles;
  - M7′: RI2 path break;
  - W1: muscle paths invalid beyond the upstream wrist range;
  - M12: PT reversal near full pronation.
- `mj_setLengthRange` was unstable on this model; geometric sampling was used instead.

## 2026-10-31 — Muscle repairs (owner request)
- Added patch `muscle_fixes_v1`:
  - EDC5 force set to its source value;
  - RI2 path made consistent with RI3–RI5;
  - 8 `lengthrange` values re-derived by MuJoCo's definition (median error on healthy muscles 0.78 mm).
- All muscles are functional, RI2 is smooth, and 39/39 directions are still correct.
- The BioHand reference model is now `wrist_rom_v1` + `muscle_fixes_v1`.

## 2026-10-31 — P5
- Added patch `limit_stiffness_v1` (numerical setting).
- Added the task runner, 8 task configs, joint brace and contact fixtures, telemetry CSV, static optimization, inverse dynamics, and determinism and Δt checks.
- Pinch failed with 4 policies; this is recorded as model finding P1, not tuned away. (Corrected 2026-11-01: the cause given then was wrong; see `reports/fixes/FIXES_REPORT.md`.)

## 2026-10-31 — P6
- Added `simulation/api.py` (session, frames, CSV/JSON export, Godot playback, fingerprint), `schemas/` v1.0.0 and `scripts/biohand.py`.
- Added jsonschema as a dependency.

## 2026-11-01 — P7, P8, P9
- P7: viewer completed and checked headlessly; tests found and fixed the cylinder orientation.
- P8: 100 published moment-arm values compared (12 measured, 12 attachment-derived, 76 source-model), sensitivity, performance and a clean-environment install.
- P9: release documents written. Two criteria stay open: a separate clean machine, and a release tag (needs git).

## 2026-12-26 — D4: reference model v2
- Decided by the owner after D3. Rules written first: `data/experiments/reference_model_v2.yaml`.
- `finger_dynamics_v2` and `finger_timestep_v1` are part of the reference model; `pinch` has the contact, friction and controller tested in D3.
- Version 1 is frozen as `REFERENCE_V1`; D1 to D3, the first N3 study and the fixes of November run on it.
- Settings that were counted in steps of 2 ms now keep their length in seconds: controller periods, delays, recording intervals.
- The model fingerprint now covers springs, contact and solver settings.
- Recorded again: P2 to P6, P8, M1, M3, N1, viewer data, playback runs, and N3 as version 2 (finger stiffness and damping vary too).
- Findings:
  - all 8 tasks pass; pinch in 92 % of the runs with published spreads;
  - without the source-less friction setting pinch still fails;
  - the pinch starts with a jerk: the index finger closes to its limits before it opens to the pinch. The criteria look only at the last 0.5 s;
  - finger stiffness now drives most uncertainty bands; 28 of 184 are withheld, and the edges of passive fingers depend on the assumed shape of the spread;
  - runs in which the finger collapses multiply the last digit of the solver's result, so only their verdict can be repeated;
  - the provenance manifest listed 3 of 6 patches; all 8 are listed now.

## 2026-12-28 — D4 approved; D5: a gradual start of the pinch
- The owner approved D4 and asked for a target that moves gradually, with only the pinch and its bands recorded again.
- Rules written before the first run: `data/experiments/pinch_start_v1.yaml`. Shape: minimum angular jerk (Friedman and Flash 2009, equation 12). Arrival times 0.5, 0.75 and 1 s, the first that meets every rule is used.
- All three met the rules, so 0.5 s is used. 0.75 s passed in 100 of 100 varied runs, against 90 for 0.5 s; changing to it is left to the owner.
- Recorded again for the pinch only: P5, P6, P8 sensitivity, the playback run and 400 runs of N3. The files of the other tasks are identical.
- Findings:
  - the recorded pinch gives the same force and posture without the jerk, and its course no longer depends on the time step;
  - 383 of 400 varied runs pass (D4: 368); an index joint reaches its limit in 2 runs instead of 284;
  - 7 joint bands of the pinch are withheld instead of 4, because the share of collapsed runs (4 %) lies next to the edge of the band (5 %);
  - the viewer matched bands by model only and would have drawn the new band over an old run; it now checks the task settings too.

## 2026-12-28 — D6: a closing time of 0.75 s for the pinch, not adopted
- The owner asked to fix 0.75 s, test it on 400 runs and adopt it only if it does better.
- Rules written before the runs: `data/experiments/pinch_start_v2.yaml`. The first 100 draws had raised the question, so the 300 others decide.
- Findings:
  - 398 of 400 runs pass at 0.75 s, 383 at 0.5 s; on the 300 new draws 298 against 293;
  - there it repaired 6 runs and lost 1. The rule asked for 5 repaired and none lost, or 7 and at most 1. One of four rules is not met, so 0.5 s stays;
  - not judged by a test fixed in advance: 393 runs pass and also stay near the moving target, against 283, and 1 joint band would be withheld instead of 7;
  - the pinch, its bands and its recordings were not changed.

## 2026-12-28 — Release 0.2.0
- The owner asked for the release and for a check that nothing private is published.
- Removed from the published files: a local path in `reports/P1/p1_model_audit_output.json`, folder locations and disk use in the P0 audit, and a fixed Godot folder in the viewer tests. The path was also removed from the earlier history, so the commits of 0.1.0 have new identifiers. Nothing else in them changed.
- GitHub's checks found two faults that the development computer hid. The new tests failed instead of skipping without the model. The model fingerprint differed between computers in the last bit of a few values, so the viewer would have hidden the uncertainty bands of runs recorded elsewhere. The fingerprint now rounds to 9 significant digits; the stored ones were relabelled after rebuilding each model, and no result changed.
- The two old D1 pinches (2 ms steps) depend on the processor: GitHub's computers gave 0.74 N and 0.46 N, against 0.80 N and 0.40 N in the evidence. The verdicts are the same.

## 2026-12-28 — D6 closed
- The owner keeps the closing time of 0.5 s for `pinch`, as published in 0.2.0. The task, its bands and its recordings are unchanged.
