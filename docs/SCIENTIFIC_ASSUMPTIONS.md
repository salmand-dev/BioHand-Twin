# Scientific Assumptions Register

This register lists every assumption a result in this project depends on.
- **One row per assumption:** what it is, its evidence class, the file that holds it, and what it limits.
- **The files are the authority.** This page only points to them. `tests/test_m7_docs.py` checks that every file named here exists, and that every row has one of the classes below.

**Evidence classes:**

| Class | Meaning |
|---|---|
| measured | Taken from a measurement on humans, cited |
| literature | Taken from a published source that is not itself a measurement (an anatomy text, a model paper) |
| inherited | Comes unchanged from the reference model (MyoSim / MoBL-ARMS / 2nd-Hand) |
| estimated | Derived by a rule fixed in advance from other data (e.g. mapping, analogy, reproduction) |
| tuned | Chosen to make a numerical method or controller work. Not a property of the hand |
| design | A modelling decision of this project, explained in the file. Not a property of the hand |
| illustrative | Chosen to demonstrate behaviour. Has no claim to physiology |
| unavailable | No value exists in the model; the quantity is absent |

## Skeleton and joints

| ID | Assumption | Class | File | Limits |
|---|---|---|---|---|
| S1 | Carpals and metacarpals II–V form one rigid block; the elbow and shoulder are fixed | inherited | `docs/JOINTS_AND_DOF.md` | No two-row wrist, no palmar arch |
| S2 | Wrist range ±70° flexion, 25° ulnar and 10° radial deviation (MoBL-ARMS source values) | inherited | `data/patches/wrist_rom_v1.yaml` | Deviation is below published activity needs |
| S3 | Forces are claimed only inside flexion ±45°, deviation ±10° | estimated | `docs/MUSCLE_MODEL.md` | Muscle paths break or reverse beyond it |
| S4 | Inertias of the thumb, metacarpals and carpals are numerical floors | inherited | `docs/P1_SCIENTIFIC_GAP_ANALYSIS.md` | Thumb timing and accelerations are not physiological. The phalanges of digits 2–5 have published values (S11) |
| S5 | Joint-limit stiffness: time constant 4 ms (fingers: see S13) | tuned | `data/patches/limit_stiffness_v1.yaml` | A numerical setting |
| S6 | Passive joint stiffness: measured for wrist, forearm, index MCP | measured | `data/sources/passive_joint_stiffness.yaml` | Linear, direction-independent |
| S7 | Passive stiffness of the thumb, as assumed in a published model | literature | `data/patches/passive_stiffness_v1.yaml` | An assumption of that model, not a measurement |
| S8 | Reference model v1 only: passive stiffness of MCP 3–5, by analogy with the index | estimated | `data/patches/passive_stiffness_v1.yaml` | Replaced by S12 |
| S9 | Reference model v1 only: no passive stiffness for MCP abduction, PIP, DIP | unavailable | `data/patches/passive_stiffness_v1.yaml` | Replaced by S12 |
| S10 | Joint damping of 0.05 N·m·s/rad in the thumb, and the damping of wrist and forearm | inherited | `docs/JOINTS_AND_DOF.md` | No source |
| S11 | Phalanx masses and inertias of digits 2–5 from a published model | literature | `data/patches/finger_dynamics_v2.yaml` | One hand size |
| S12 | Stiffness and damping of MCP (both directions), PIP and DIP of digits 2–5, means of 23 people | measured | `data/patches/finger_dynamics_v2.yaml` | One study; linear; neutral angle taken as 0° because it is not printed. Relaxed muscles of the model can add to it |
| S13 | Armature 1e-6 kg·m² and stiffer limits for these joints | tuned | `data/patches/finger_dynamics_v2.yaml` | Numerical settings, chosen on tasks without contact |
| S14 | In the task `pinch`, fingertip contact follows the force law of the index pulp; same law for the thumb | literature | `data/sources/fingertip_pulp.yaml` | No other task uses it. No measurement of the thumb was found; no lasting relaxation or friction data |
| S15 | Timestep 0.5 ms with the Euler integrator | tuned | `data/patches/finger_timestep_v1.yaml` | Numerical setting. Within 0.52° of 0.25 ms in tasks without contact (D3); not checked for strong co-activation of the finger muscles |
| S16 | In the task `pinch`: elliptic friction cone with `impratio` 10 against creeping fingertips; controller update of 2 ms without delay | tuned | `data/experiments/tasks/pinch.yaml` | No measured source. The result of pinch depends on them: 0 % with MuJoCo's default friction, 76 and 91 % with stricter settings, 100 % with this one (D3) |
| S17 | Posture limit of 20° in the task `pinch` | illustrative | `data/experiments/tasks/pinch.yaml` | A task definition, chosen when the recorded runs were known |
| S18 | In the task `pinch`, the target angles follow a minimum angular jerk curve | literature | `data/sources/finger_grasp_trajectory.yaml` | Described the index finger best of three models, in 4 people reaching for objects. Used here for the thumb too, which the source did not test |
| S19 | In the task `pinch`, the target arrives after 0.5 s | illustrative | `data/experiments/pinch_start_v1.yaml` | A task setting; no measured closing time was found. The share of varied runs that pass depends on it: 90, 100 and 99 of 100 for 0.5, 0.75 and 1 s (D5); 383 and 398 of 400 for 0.5 and 0.75 s (D6) |

## Muscles

| ID | Assumption | Class | File | Limits |
|---|---|---|---|---|
| M1 | All muscles share generic force–length, force–velocity and passive curves | inherited | `docs/MUSCLE_MODEL_EQUATIONS.md` | No muscle-specific curves |
| M2 | Rigid tendons, no pennation, no fibre/tendon split | inherited | `docs/MUSCLE_MODEL_EQUATIONS.md` | No tendon slack or compliance |
| M3 | Activation time constants 10 ms / 40 ms (Millard et al. 2013 form) | inherited | `docs/MUSCLE_MODEL_EQUATIONS.md` | Same for every muscle |
| M4 | Intrinsic peak forces of the source model | inherited | `docs/MUSCLE_MODEL.md` | Placeholders in the source |
| M5 | Peak force of added muscles = PCSA (one specimen) × 0.55 N/mm² (quadriceps) | literature | `data/sources/mirakhorlo2016_thumb.yaml` | One specimen; tension from another muscle |
| M6 | Added muscles' attachment points mapped to the model by a similarity transform (~7 mm error) | estimated | `scripts/fix_derive_thumb_intrinsics.py` | Straight paths, no wrapping |
| M7 | Flexor digiti minimi brevis: source labels swapped, corrected by a geometric rule | estimated | `reports/M2/hypothenar_derivation.json` | Not confirmed by the authors |
| M8 | Abductor digiti minimi is represented by `UI_UB5` (ratio 0.52 against a limit of 0.5) | estimated | `reports/M2/hypothenar_derivation.json` | A marginal decision |
| M9 | Re-derived length ranges, EDC5 force and RI2 path | estimated | `data/patches/muscle_fixes_v1.yaml` | Provisional |
| M10 | Identities of the combined intrinsic actuators, inferred by position | estimated | `data/anatomy/muscle_catalog.yaml` | 12 names unresolved |

## Anatomy references

| ID | Assumption | Class | File | Limits |
|---|---|---|---|---|
| A1 | Muscle names from Terminologia Anatomica 2 (v2.07) | literature | `data/anatomy/glossary.yaml` | Bone names still provisional |
| A2 | Origin, insertion and nerve supply from Gray's Anatomy, 20th ed. (1918) | literature | `data/anatomy/innervation.yaml` | No modern cross-check; variations not modelled |
| A3 | Flexor digitorum profundus supplied by both median and ulnar nerves, with no split by digit | literature | `data/anatomy/innervation.yaml` | The 1918 text gives no split |

## Neural control

| ID | Assumption | Class | File | Limits |
|---|---|---|---|---|
| N1 | Motor-unit pool parameters (120 units, RR 50, RP 100, rates 8–35 imp/s) | literature | `data/sources/potvin_fuglevand2017_motor_units.yaml` | Generic; same pool for every muscle |
| N2 | Contraction-time formula and maxR decrease, identified by reproducing 2,216 units | estimated | `data/sources/potvin_fuglevand2017_motor_units.yaml` | Two alternatives within 15 units |
| N3 | The pool is a static drive-to-excitation map (no twitch, fatigue or adaptation) | design | `neuromuscular/motor_units.py` | Avoids double activation dynamics |
| N4 | PID gains chosen by a rule on the nominal plant without delay | tuned | `reports/M3/neural_experiments.json` | Not suited to large delays |
| N5 | Reflex gains | illustrative | `scripts/m3_neural_experiments.py` | Not fitted |
| N6 | Sensor delays are sweep values from 0 to 120 ms | illustrative | `docs/NEURAL_CONTROL.md` | No physiological latency claimed |
| N7 | The controller's internal model is the nominal plant | design | `neuromuscular/controllers.py` | Mismatch experiments only perturb a copy |

## Nerve lesions (N1)

| ID | Assumption | Class | File | Limits |
|---|---|---|---|---|
| L1 | A lesion removes the actuators of every part a matching Gray 1918 link names; part-level links remove only those parts | literature | `simulation/lesions.py` | Variations and level of injury not modelled |
| L2 | A lesion acts only on excitation; passive muscle force stays | design | `simulation/lesions.py` | No atrophy, contracture, adaptation or sensory loss |
| L3 | Muscles supplied by two nerves are shown as two bounds ("keep" and "remove") | design | `docs/NERVE_LESIONS.md` | The source gives no split by digit |
| L4 | Loss is measured as active isometric torque capacity per joint direction at the current posture | design | `simulation/lesions.py` | Not dexterity; depends on the model's moment arms |

## Uncertainty bands (N3)

| ID | Assumption | Class | File | Limits |
|---|---|---|---|---|
| U1 | Only parameters with a published spread vary: 3 wrist and forearm stiffnesses, stiffness and damping of 16 finger joints, 17 forearm muscles, 1 specific tension | design | `data/experiments/uncertainty_v2.yaml` | Everything else is fixed, so the band is a lower bound of the uncertainty |
| U2 | Peak force varies between people in proportion to PCSA, with the relative spread of ten living adults | literature | `data/sources/holzbaur2007_muscle_pcsa.yaml` | The model's own mean forces come from another source; specific tension is taken as equal in everyone |
| U3 | Forearm muscles share one body-size factor; what is left per muscle is the spread of its PCSA fraction | estimated | `simulation/uncertainty.py` | The source reports the shared scaling, not a covariance table |
| U4 | Log-normal shape with the published mean and SD; checked against a normal shape | design | `data/experiments/uncertainty_v2.yaml` | The sources give no shape. For passive fingers it matters: band edges move by up to 46° |
| U5 | Wrist stiffness, finger stiffness and damping, body size and specific tension are independent of each other; both directions of one stiffness vary together | design | `data/experiments/uncertainty_v2.yaml` | No source relates them |
| U6 | Finger stiffness and damping vary together as in the 23 measured people; a gap in the tables counts as the mean of that joint | estimated | `simulation/uncertainty.py` | One study; people with stiff fingers have more damping too |

## Real data

| ID | Assumption | Class | File | Limits |
|---|---|---|---|---|
| D1 | Ninapro DB9 angles are in degrees | estimated | `data/mappings/ninapro_db9_to_biohand.yaml` | Not stated by the source; magnitudes rule out radians |
| D2 | File labels MCP2_a, MCP4_a, MCP5_a are the MCP2-3, 3-4, 4-5 abduction sensors | estimated | `data/mappings/ninapro_db9_to_biohand.yaml` | Supported: the excluded sensor's column never varies |
| D3 | Relative abduction = difference of two model abduction angles | estimated | `data/mappings/ninapro_db9_to_biohand.yaml` | Results put the relation in doubt |
| D4 | Tolerance 5° beyond the model range (calibration precision) | literature | `scripts/m4_ninapro_kinematics.py` | Glove error can exceed it |
| D5 | Decimation to 100 Hz keeps every measured glove sample (glove below 25 Hz) | literature | `scripts/m4_ninapro_kinematics.py` | — |

## Tasks and display

| ID | Assumption | Class | File | Limits |
|---|---|---|---|---|
| T1 | Contact parameters are MuJoCo defaults | inherited | `simulation/tasks.py` | Contact force is not validated |
| T2 | Task fixtures (grip cylinder, pinch pairs, braces) are apparatus, not anatomy | illustrative | `data/experiments/tasks/pinch.yaml` | Task-specific |
| T3 | Muscle groups are a control convenience | illustrative | `data/experiments/muscle_groups.yaml` | Not an anatomical classification |
| V1 | Muscle tube radius = 0.3 mm + 0.12 mm × √(peak force) | illustrative | `godot_app/scripts/muscle_tubes.gd` | Not anatomical size or shape |
| V2 | Nerve shapes: Z-Anatomy nerves from one other body, fitted by bone registration and carried by the nearest bones. No nerve is part of the model | illustrative | `scripts/n2_fit_nerves.py` | No sliding or tension; digital nerves were also used to refine the source's finger pose; distances and distortion in `reports/N2/nerve_fit_report.json` |
| V3 | Muscle bellies: the thick part of BodyParts3D meshes from one other body, fitted by bone registration (source pose estimated from bones and tendons) and carried by the computed paths, with the twist spread between the bodies where each path starts and ends | illustrative | `scripts/n2_fit_meshes.py`, `simulation/tissue_shape.py` | Not computed; size and position from the source body; fitting error and distortion in `reports/N2/fit_report.json` |
| V4 | The belly takes up the whole change in path length (as with the model's rigid tendons) and widens as length^−0.5, which keeps its volume nearly constant | illustrative | `simulation/tissue_shape.py` | The widening is not computed by the model; the length ratio is limited to 0.5–1.6 |
| V5 | Tendons drawn as round tubes on the computed paths, with the cross-section area measured on the source mesh and the radius kept within 0.5–3 mm | illustrative | `scripts/n2_fit_meshes.py` | Real tendons are often flat |
| V6 | Muscle red, tendon ivory, nerve yellow and fibre streaks along the path | illustrative | `godot_app/scripts/shape_skin.gd`, `godot_app/scripts/nerve_skin.gd` | Display convention; pennation is not known to the model |
| V7 | In the source body's pose only, the DIP angle is 2/3 of the PIP angle, and digit angles may lie up to 25° outside the model's joint ranges. No source is cited for the ratio | illustrative | `scripts/n2_fit_meshes.py` | Places the source meshes; never simulated |
