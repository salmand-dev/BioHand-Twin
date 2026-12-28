# D4 — The Measured Finger Values Become Part of the Reference Model

> **Note, 2026-12-28:** Approved by the owner. The jerky start of the pinch (point 5 below) was removed afterwards: `reports/D5/D5_REPORT.md`. This report is left as it was written. Its pinch is kept in `data/experiments/archive/d4/pinch.yaml`, and the bands of that pinch in `reports/D4/pinch_bands_d4.json`; `reports/P5`, `reports/P8` and `reports/N3` now hold the new one.

- **Date:** 2026-12-26. Decided by the owner after D3: use the finger values, the 0.5 ms step and the new pinch, and record everything again.
- **Rules:** `data/experiments/reference_model_v2.yaml`, written before anything was switched on.
- **Evidence:** `reports/D4/acceptance.json`, `reports/P5/p5_tasks_summary.json`, `reports/N3/uncertainty_summary.json`, `reports/P8/sensitivity.json`.
- **Status:** all four acceptance rules are met. Approved by the owner on 2026-12-28.

## 1. Main results

1. **All 8 tasks pass,** `pinch` included. It holds 1.11 N with the index finger within 8.5° of its target. Before, the finger ended 40° off.
2. **The other seven tasks end almost where they did.** Only two results moved clearly: the thumb now comes closer to the index finger, and the grip proxy presses harder.
3. **Pinch is much better, but not robust.** When stiffness, damping and strength vary as published between people, **92 %** of 400 runs meet both criteria. Before, 67 % met the force and none the posture.
4. **Pinch rests on a friction setting without a source.** With MuJoCo's default friction it still fails.
5. **The new pinch starts with a jerk.** The index finger closes to its limits within 0.16 s, before it opens to the pinch. D3 had not reported this (section 5).
6. **The live view still runs in real time,** after its server and the neural layer were made faster. In the heaviest mode the reserve is small (section 6).

## 2. What changed in the model

| | Reference model v1 | Reference model v2 |
|---|---|---|
| Inertia of the phalanges (digits 2–5) | numerical floors | values of a published model |
| Springs of the 16 finger joints | index MCP measured, MCP 3–5 estimated, others none | means of 23 measured people |
| Damping of the 16 finger joints | 0.05 N·m·s/rad, no source | means of the same 23 people |
| Time step | 2 ms | 0.5 ms |
| Contact in `pinch` | MuJoCo's defaults | measured fingertip pulp; elliptic friction, `impratio` 10 |
| Controller in `pinch` | every 10 ms | every 2 ms, without delay |

- **Unchanged:** thumb, wrist, forearm, all muscles and their paths. A test compares both models field by field.
- **Version 1 can still be built** (`REFERENCE_V1` in `simulation/patches.py`), with its pinch task in `data/experiments/archive/`. The studies D1 to D3 and the fixes of November run on it.

## 3. The acceptance rules

| Rule, fixed in advance | Result |
|---|---|
| All 8 tasks meet their criteria and are numerically healthy | **Met** |
| Two runs of a task are identical | **Met** |
| Same verdict at 0.25 ms; tasks without contact change by at most 2° | **Met:** 8 of 8 verdicts the same; largest change without contact 0.52° (thumb opposition) |
| The live view runs in real time on the development computer | **Met:** 0.98 to 1.00 times real time in all three modes |

## 4. The tasks before and after

| Task | Measure | Version 1 | Version 2 |
|---|---|---|---|
| Hand closing | share of full flexion | 1.004 | 1.002 |
| Hand opening | share of flexion left | −0.001 | −0.000 |
| Thumb opposition | thumb–index distance against the start | 0.55 | **0.20** |
| Pinch | mean force | 0.80 N | 1.11 N |
| Pinch | largest posture error | **40° (failed)** | **8.5°** |
| Power grip (proxy) | mean force | 273 N | 331 N |
| Rest | fastest joint after 4 s | 0.026 rad/s | 0.024 rad/s |
| Wrist deviation | radial / ulnar | 10.1° / 21.8° | 10.1° / 21.4° |
| Wrist flexion-extension | flexion / extension | 63.8° / 70.1° | 63.9° / 70.0° |

- **The grip force is not grip strength,** in either version. It follows from the fixture, the chosen excitations and the contact settings.
- **Rest** still misses its limit after 2 s (0.089 rad/s against 0.05). The slow part is the forearm, which D4 does not touch.
- **Single muscles:** all 45 still move their main joint in the expected direction. One side effect is new: `FDP4_r` alone tilts the ring finger at the MCP joint to the other side than its lever at rest predicts.

## 5. Pinch start, uncertainty bands and sensitivity

**The start of the pinch.** All three index joints reach 90° at 0.16 s. From 0.58 s on the finger stays within 10° of its target.
- **It comes from the controller,** which demands the whole way at once from a light finger. No person pinches like that.
- **Its course depends on the time step:** at 0.25 ms the finger takes another way and is up to 75° elsewhere at 0.14 s. The end is the same within 0.3°.
- **The criteria do not see it.** They judge the last 0.5 s. They were not changed.
- **Between the varied runs it differs too.** The runs that miss the pinch leave this phase later (N3).

**Uncertainty bands** (`reports/N3/N3_REPORT.md`):
- **Pinch passes in 92 % of 400 runs.** The 32 others keep enough force but miss the posture, most of them with a soft index MCP joint.
- **Finger stiffness is now the strongest driver** of most bands. Before, it was body size.
- **28 of 184 joint bands are withheld,** because they did not converge (before: 1). In the grip this concerns 11 of 23 joints.
- **The edges for passive fingers are rough.** They move by up to 46° if another shape of the spread is assumed.

**Sensitivity,** one change at a time, 12 changes per task (`reports/P8/sensitivity.json`):
- **Only one of 96 changes alters a verdict:** `pinch` with MuJoCo's default friction (0.75 N, posture error 53°). Before, `pinch` changed its verdict in 4 of 9.
- **The grip force remains sensitive:** 253 to 405 N, mostly with muscle strength and friction (before: 213 to 347 N).

## 6. The neural layer and the live view

- **The wrist experiments of M3 give the same picture** (`docs/NEURAL_CONTROL.md`, section 4). For a stiffer wrist the final error falls from 6.54° to 0.37° with feedback (before: 6.65° to 0.37°).
- **Nerve lesions:** computed again, no number changed.
- **Delays and update periods keep their length in milliseconds.** They were counted in steps before and would have become four times shorter.
- **The same slip was found in the playback command** during the work: `run-task` still wrote a frame every 10 steps. It now writes one every 20 ms, and a test checks it.

**Speed of the live view.** Four times the steps cost more than the old code could deliver.
- **The measurements during the work varied from 0.34 to 0.98** in the heaviest mode, because tests of another project used the whole processor at times.
- **Two changes made it faster. Results differ by rounding only** (at most 3·10⁻¹⁷ in the excitation):
  - the neural layer leaves out muscles whose motor units are all silent (1.4 times faster);
  - a late server no longer pauses between two frames (16 ms each time on Windows).
- **After the changes,** three runs of 36 s. Load is what other programs used before or after the run:

| Run | Load | Muscle mode | Neural mode | Neural, reflex and motor units on |
|---|---|---|---|---|
| 1 | 45 % | 1.00 | 1.00 | 1.00 |
| 2 | 21 % | 1.00 | 1.00 | 0.98 |
| 3 | 7 % | 1.00 | 1.00 | 0.98 |

- **The heaviest mode has little reserve.** One step takes about 0.38 ms of the 0.5 ms available. On a slower or busy computer it runs slower than real time and the viewer shows by how much. No physics is skipped.
- **The verdict counts runs with a load of up to 25 %.** That limit was set after the first measurements; here all three runs pass, with or without it.
- **Plain simulation** runs 5 times faster than real time (version 1: 21 times), measured once.

## 7. For users of the Python interface

- `session.step(n)` covers a quarter of the time it did, because a step is 0.5 ms.
- The model fingerprint now also covers springs, contact and solver settings. It differs from release 0.1.0 even for the same model, so old playback runs show no uncertainty band.
- `record()` and `run-task` take a frame every 20 ms unless told otherwise.

## 8. Limits

- **Adoption is not validation.** The fingers now follow published values, but no simulated movement was compared with a measured one.
- **One study** gives the springs and damping: relaxed hands, small movements. Phalanx inertias are for one hand size.
- **The start of the pinch is not a hand movement** (section 5).
- **The fast controller of `pinch` is a technical one.** No person reacts within 2 ms, so the pinch says nothing about how people control theirs.
- **The thumb, metacarpals and carpals keep numerical floors** as inertias, and the thumb keeps assumed springs.
- **Four times the steps:** a simulated second takes about four times as long to compute.

## 9. Reproduction

```
.venv/Scripts/python.exe scripts/p5_run_tasks.py
.venv/Scripts/python.exe scripts/d4_acceptance.py
.venv/Scripts/python.exe scripts/n3_uncertainty.py
.venv/Scripts/python.exe scripts/p8_sensitivity_performance.py
```

**Tests on 2026-12-27:** 456 pass, in three parts. ruff and mypy are clean. The tests change no file of the project.
