# Known Limitations (release summary)

Full detail and evidence: `docs/P1_SCIENTIFIC_GAP_ANALYSIS.md`, `docs/SCIENTIFIC_ASSUMPTIONS.md` and `reports/` (P0–P9, M1–M7).

## What this is
A research and education tool: a generic model, built from MoBL-ARMS and 2nd-Hand through MyoSim, with eight documented BioHand patches. **It is not a medical device, not patient-specific and not clinically validated.**

## Anatomy
- The 8 carpal bones and metacarpals II–V move as **one rigid block**. There is no two-row wrist and no palmar arching.
- The elbow and shoulder are fixed. The forearm rotates by one hinge.
- **Muscles added from one cadaver specimen (Mirakhorlo et al. 2016), mapped by rule:** abductor and flexor pollicis brevis, adductor pollicis and flexor digiti minimi brevis.
  - Their paths are straight.
  - The mapping uncertainty is about 7 mm.
  - Their force comes from a specific tension measured on the quadriceps.
  - One source table had swapped labels, which were corrected by a geometric rule (M2).
- **Abductor digiti minimi** is represented by the existing `UI_UB5` actuator. This is a marginal decision by a rule fixed in advance (M2).
- **Not represented:**
  - opponens digiti minimi (it would cross no joint in this model);
  - the supinator, biceps and brachioradialis;
  - palmaris brevis.
- **Combined actuators:** the interossei and lumbricals are combined with bands of the extensor mechanism (`LU_RB*`, `UI_UB*`, `RI*`). Their identities are inferred by position.
- No extensor-hood network, ligaments, capsules, pulleys, sesamoids or skin.
- **Names:**
  - 33 of 45 actuator names are verified against Terminologia Anatomica 2.
  - The 12 combined intrinsic actuators remain unresolved.
  - Bone names are provisional.
- **Innervation:** from Gray's Anatomy (1918) only. No modern cross-check was possible. Variations are listed but not modelled.

## Muscles and forces
- All muscles share MuJoCo's generic force curves and time constants (`docs/MUSCLE_MODEL_EQUATIONS.md`). Only peak force and length range differ.
- **Tendons do not stretch**, and there is **no pennation**.
- **Intrinsic peak forces are placeholders** in the source model.
- OP drives the thumb into abduction rather than toward the fingers. PT reverses its action near full pronation.
- The `lengthrange` of 8 muscles was re-derived, and 1 tendon path was changed by patch (provisional).

## Wrist
- **Kinematic range:** ±70° flexion, 25° ulnar and 10° radial deviation. **Deviation is below published activity needs.**
- **Forces and torques are only claimed inside the validity envelope** (flexion ±45°, deviation ±10°). Beyond it, muscle paths break or reverse. Telemetry and the viewer flag this.

## Dynamics
- **Timing and accelerations are not validated.** Digits 2–5 have published inertias and measured springs and damping (patch `finger_dynamics_v2`, part of the model since 2026-12-26), but no simulated motion was compared with a measured one.
  - **The thumb, metacarpals and carpals still have numerical floors as inertias,** and the inherited damping without a source.
  - The finger springs and damping are means of one study with 23 people, for a relaxed hand and small movements. Relaxed muscles of the model can add to them.
- **The light fingers need small steps:** 0.5 ms instead of 2 ms. Strong co-activation of the finger muscles was not checked at this step.
- **The pressed index finger is unstable by itself** and would buckle within 20 to 31 ms (D3). In the task `pinch` a fast controller without delay holds it. People probably use muscle stiffness instead.
- **Fingertips creep.** MuJoCo's friction is soft: a fingertip held by friction slides slowly (505 mm/s in a test with light fingers and the default setting). `pinch` uses a stricter setting, chosen by a test and **without a measured source**. All other tasks use the default.
- **Contact softness follows the mass of the touching bodies** (MuJoCo's default). Contact forces therefore depend on the inertia values. Only `pinch` uses a measured fingertip law (`simulation/contact.py`).
- **Passive joint stiffness** is linear and direction-independent: measured for the wrist, forearm and all joints of digits 2–5, **assumed for the thumb**.
- Limit stiffness is a tuned numerical setting.

## Neural control (M3)
- **Everything in `neuromuscular/` is a computational abstraction.** That includes the sensors, reflexes and controllers. Their gains are illustrative, and none is validated against human data.
- **The motor-unit pool is generic** (Potvin & Fuglevand 2017) and applied unchanged to every muscle.
  - Two of its details were identified by reproducing a published value, not read from the source.
  - One stated value of the article does not match its equations.
- **Delayed stretch reflexes amplify perturbations at higher gains** in this model. This is a property of these abstractions, not a statement about human reflexes.

## Real data (M4)
- **Only Ninapro DB9 kinematics have been used.** EMG waits for the licence of DB1 and DB2.
- **The joint-range comparison cannot separate model limits from glove error.** Many glove values, for example at the DIP joints, are physically impossible.
- **No motion trajectory has been compared** with a measured one.

## Functional outputs
- **Thumb–index pinch** holds about 1.1 N and its posture. When stiffness, damping and strength vary as published between people, 96 % of the runs do (N3). Most of the others have a soft index MCP joint.
  - **It depends on a friction setting without a source.** With MuJoCo's default friction it fails.
  - **Its start is smooth, not measured.** The target follows a published curve, but the closing time of 0.5 s is a choice, and the share of runs that pass depends on it: 383 of 400 at 0.5 s, 398 at 0.75 s (D6). The index finger goes up to 14° too far before it settles. The criteria look at the last 0.5 s only (D5).
  - Its activations come from an optimizer.
  - Maximum-force estimates are quasi-static and not validated.
- **The grip-proxy force is not grip strength.** It changes considerably with F_max and contact settings.
- Collision capsules of adjacent fingers overlap. Hand self-contact is off unless a task adds it.

## Uncertainty bands (N3)
- **They cover only what a source gives a spread for:** three wrist and forearm stiffnesses, the stiffness and damping of 16 finger joints, 17 forearm muscles and one specific tension. Geometry, moment arms, muscle curves, the hand's own muscles, thumb stiffness, inertia, friction and the task's input are fixed.
- **So a narrow band does not mean a curve is right.** It is not a confidence interval of a real hand, and no measured motion was compared with it.
- **The edges of passive fingers are rough.** They depend on the assumed shape of the spread: a normal instead of a log-normal shape moves some of them by up to 46°. No source settles the shape.
- **31 of 184 joint bands are withheld,** because their percentiles did not settle within 400 runs. For the grip these are 11 of 23 joints, for the pinch all four of the index finger and three of the thumb.
- **When the hand opens, the little finger can end at either side limit,** although its sideways spring is now a measured one.
- **Joint limits hide the spread:** a finger that is pressed against its limit ends at the same angle in every run.

## Validation
- **Only the comparisons in `reports/P8/P8_REPORT.md` and `reports/M7/VALIDATION_REPORT.md` exist.**
  - Of 12 measured wrist moment arms, 4 fall outside the 2 SD criterion, and most are overestimated.
  - The optional `moment_arm_calibration_v1` is a fit to those same data, so it is not validation and is off by default.
- **No measured validation for:**
  - the thumb or the other intrinsics;
  - forces;
  - EMG;
  - trajectories.

## Viewer
- **Playback and live modes.** The live link binds to this computer only (`docs/LIVE_LINK.md`).
- **Muscle tubes:** thickness shows relative peak force, not anatomical size.
- **Anatomical muscles and nerves (N2, optional, built locally) are illustrative.**
  - **They come from one other body,** fitted to this skeleton. They are not this model's anatomy, and nobody's in particular. The model computes no muscle shape and has no nerves.
  - **Display rules, not measurements:** the colours, the fibre streaks, the round tendon section, and how much a belly widens when it shortens.
  - **Tendons follow the model's paths,** so a tendon is only as anatomical as the path. Where the model has a straight line through free space, the tendon does too (the thumb flexor, for example).
  - **Flexor pollicis brevis is a mirror image:** the source file lies on the left side.
  - **Nerves follow the bones.** They do not slide, tighten or avoid tissue, and they may pass through muscles.
  - **Fitting errors and distortion** are in `reports/N2/fit_report.json` and `nerve_fit_report.json`.
- **No person has used the live workspaces.** There is no usability study. The viewer was exercised with real input through desktop automation (P7) and by headless checks.

## Software
- **CI** runs the Python tests from a clean install on Windows and Linux. Results agree within tolerances, not bit for bit. The processor matters, not only the system: the pinch force of two old runs (D1) differed by up to 0.07 N between computers.
- **Untested on macOS.** The Blender build and the viewer were tested on one Windows machine only.
- **The Godot checks run locally only.** They need Godot and the locally built bone geometry, so they skip in CI.
