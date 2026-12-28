# Next Release Plan (N1–N4)

- **Approved by the owner on 2026-11-17:** proposals 2, 3 and 4 of `docs/NEXT_RELEASE_PROPOSALS.md`, and the anatomical meshes of proposal 5.
- **Rules:**
  - The project rules and the owner decisions in `docs/NEUROMUSCULAR_PLAN.md` apply unchanged.
  - Each milestone ends with a report and passing tests, and waits for the owner's approval.

## N1 — Nerve-lesion lessons

**Status: complete (2026-11-17), `reports/N1/N1_REPORT.md`.**

**Goal:** the learner chooses a nerve or a branch and sees which movements this model can no longer produce.

**Method:**
- **Lesion set:** the actuators supplied by the lesioned nerve or branch, from the Gray 1918 links (`data/anatomy/innervation.yaml`).
  - A **muscle-level link** removes all actuators of that muscle.
  - A **part-level link** removes only those parts (as in the M6 highlight).
  - A **nerve lesion** includes all its branches.
  - A **branch lesion** includes only the links naming that branch.
- **Muscles supplied by two nerves** (flexor digitorum profundus): the source gives no split by digit, so the lesson does not choose one. A setting, **shared: keep** (default) or **shared: remove**, shows the two bounds. Both are reported.
- **How a lesion acts:** only through excitation. The excitation of every lesioned actuator is held at 0, in muscle mode and in neural mode. **Passive muscle force stays**, as MuJoCo computes it. There is no atrophy, contracture, adaptation or sensory loss.
- **Measure:** isometric joint-torque capacity per joint and direction, at the current posture.
  - Capacity = Σ max(0, moment arm × maximum active force) over the actuators still available. This is the exact maximum of a problem that is linear in activation, with activation in [0, 1].
  - Shown as a percentage of the intact capacity.

**Acceptance:**
- Lesioned actuators have zero excitation in both modes; all other actuators behave exactly as without a lesion (test).
- Capacity equals an independent linear-programming solution (test).
- Both shared-muscle settings are reported for each nerve.
- The viewer has lesion controls in the Anatomy tab with the capacity table, and the headless check covers them.
- Labels say: "the motor effect of removing these actuators in this model".

## N2 — Anatomical meshes (proposal 5, options B and C)

**Status:** step 1 done (2026-11-17), `reports/N2/N2_STEP1_REPORT.md`. Step 2 done (2026-12-25), `reports/N2/N2_STEP2_REPORT.md`: muscles and nerves. Approved by the owner on 2026-12-25.

**Owner decisions (2026-11-17):**
1. Start step 2.
2. Include nerves now and check their licences later. The Open 3D Model site could not be reached safely, so nerves are taken from Z-Anatomy (CC BY-SA 4.0, verified) if it contains them.
3. Adopt the more permissive licence statement for BodyParts3D: CC BY 4.0.

**Step 2 pieces:**

| Piece | Where it runs | What it does |
|---|---|---|
| `scripts/n2_extract_meshes.py` | Colab | Extracts and simplifies the meshes |
| `scripts/n2_zanatomy_nerves.py` | Colab, inside Blender | Lists and exports nerve candidates from Z-Anatomy |
| `scripts/n2_fit_meshes.py` | Locally, on the returned files | Source pose, paired bone registration, bellies and tendons, binding to the paths |
| `scripts/n2_fit_nerves.py` | Locally, on the returned files | The same registration for the nerves, then binding to the bones |
| `godot_app/scripts/shape_skin.gd`, `nerve_skin.gd` | Viewer | Place both layers every frame |

The notebook that runs the Colab pieces is `notebooks/N2_anatomical_meshes_colab.ipynb`.

**Step 1 (no import):**
- An audit of BodyParts3D, Z-Anatomy and any alternative: licence, version, which structures exist (forearm and hand muscles, tendons, nerves), format, and the source body.
- A report to the owner.

**Step 2 (only after the owner's approval):**
- Register the meshes to the model skeleton.
- Deform muscle and tendon meshes along the computed paths.
- An "illustrative shape" label, and a switch.

**Acceptance:** licence recorded; the meshes are never presented as computed; the existing viewer checks pass.

## N3 — Uncertainty bands

**Status: complete (2026-12-25), `reports/N3/v1/N3_REPORT.md`. Approved by the owner on 2026-12-26. Computed again as version 2 for reference model v2 (2026-12-27): `reports/N3/N3_REPORT.md`.**

**Method:**
- Vary, with a fixed seed, only the parameters whose range a cited source gives. Every other parameter stays fixed and is listed as "no range available".
- Run the tasks many times and report percentiles.
- The viewer draws the band around the recorded joint curve.

**Acceptance:**
- Every varied parameter cites its range.
- Convergence is checked (the percentiles are stable as runs are added).
- Results are reproducible from the seed.

## D1 — Finger dynamics (added on 2026-12-26 at the owner's request)

**Status: study complete, `reports/D1/D1_REPORT.md`. The patch is optional and replaced by the one of D2.**

Published inertias and damping for the fingers, tested on pinch before N4, because tracking a movement depends on them.
It left two values open: passive stiffness of PIP and DIP, and a measured contact stiffness of the finger pads.

## D2 — Finger stiffness, damping and fingertip contact (added on 2026-12-26 at the owner's request)

**Status: study complete, `reports/D2/D2_REPORT.md`. The patch is optional; its three open points were taken up in D3.**

Both open values are now measured ones, and the damping comes from the same experiment as the stiffness. Still open after D2:
- the index finger collapses in pinch, although the force is right: find the cause;
- the criterion of the task `pinch` looks at force only: add the posture;
- the time step must go down to 0.5 ms.

## D3 — Why the index finger collapses in pinch (added on 2026-12-26 at the owner's request)

**Status: study complete, `reports/D3/D3_REPORT.md`. Approved by the owner on 2026-12-26 and adopted in D4.**

All three points of D2 are answered: the cause is known, the task `pinch` has a posture criterion, and 0.5 ms is small enough. Reference model v1 fails the new criterion.

## D4 — Adoption of the measured finger values (2026-12-26, approved by the owner)

**Status: complete (2026-12-27), `reports/D4/D4_REPORT.md`. Approved by the owner on 2026-12-28. Rules: `data/experiments/reference_model_v2.yaml`.**

- `finger_dynamics_v2` and `finger_timestep_v1` are part of the reference model.
- `pinch` uses the elliptic friction and the fast controller of D3.
- All runs, the N3 bands and the viewer data are recorded again.

## D5 — A gradual start of the pinch (added on 2026-12-28 at the owner's request)

**Status: complete, `reports/D5/D5_REPORT.md`; published in 0.2.0. Rules: `data/experiments/pinch_start_v1.yaml`.**

- The target of `pinch` moves along a published curve and arrives after 0.5 s.
- Only the pinch and its bands are recorded again.
- 0.75 s did better in 100 varied runs. This was tested in D6.

## D6 — A closing time of 0.75 s for the pinch (added on 2026-12-28 at the owner's request)

**Status: complete, `reports/D6/D6_REPORT.md`; not adopted. Rules: `data/experiments/pinch_start_v2.yaml`.**

- 0.75 s passes 398 of 400 varied runs, 0.5 s passes 383.
- On the 300 new draws it repaired 6 runs and lost 1. The rule fixed in advance asked for a clearer result, so the pinch keeps 0.5 s.
- Open, for the owner: a test on new draws, or a choice of 0.75 s for another reason than this test.

## N4 — Tracking measured motion (Colab)

**Method:**
- Drive the model to follow Ninapro DB9 joint angles (a time-varying target for the M3 controller).
- Use only joints whose glove data the M4 summary shows to be plausible. DIP joints are excluded.
- Run on Colab. Only aggregates return: tracking error per joint, the excitation needed, and saturation.

**Acceptance:**
- Fixed subjects and movements chosen before the run.
- The result is reported whatever it is.
- **Not described as how people's muscles work:** it shows what this model would need.
