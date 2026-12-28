# D2 — Finger Dynamics: Measured Stiffness, Damping and Fingertip Contact

> **Note, 2026-12-26:** This report compares against reference model v1, which was the reference model when it was written. See `reports/D4/D4_REPORT.md` for the model used since 2026-12-26.

- **Date:** 2026-12-26. Done at the owner's request ("complete the missing values"), with the paper the owner supplied (DTIC ADA410208).
- **Rules:** `data/experiments/finger_dynamics_v2.yaml` and `data/experiments/pinch_control_v1.yaml`. Two parts were changed after the first results; section 6 says which and why.
- **Evidence:** `reports/D2/finger_dynamics.json`, `reports/D2/pinch_control.json`, `reports/D2/source_checks.json`.
- **Status:** the values are complete and in patch `finger_dynamics_v2`. **The patch is optional and off.** By the rules it is not recommended yet.

## 1. Main results

1. **The missing values are filled with measurements.** All 16 finger joints of digits 2 to 5 now have stiffness and damping measured in the same 23 people, and the fingertips a measured force law.
2. **The fingers now move like measured fingers when released.** They swing at 3.6 to 8.8 Hz (people: 6.0 to 8.2 Hz on average). In the reference model, 12 of the 16 joints have no spring at all, and the other 4 swing at 1.5 Hz or less (section 3).
3. **The resting hand settles again.** `rest_neutral` failed in D1 and passes now.
4. **Pinch is not solved.** With the task's own controller it fails in all 400 runs, because that controller becomes unstable. With a gentler controller the force criterion is met in 95 % of the runs, **but in 307 of 400 the index finger collapses**: its PIP joint ends straight. Force and posture are both right in only 90 of 400.
5. **One numerical check fails.** At the patch's time step of 1 ms, `hand_closing` is not accurate enough at the moment the fingers hit their limits. 0.5 ms would be (section 7).

## 2. The values

| Quantity | Reference model | New value | Source |
|---|---|---|---|
| Stiffness of MCP, PIP, DIP, index finger | 0.0351, 0, 0 N m/rad (springs) | 0.0366, 0.0144, 0.0029 | Tsakonas et al. 2023, 23 adults |
| Damping of MCP, PIP, DIP, index finger | 0.05 N m s/rad each | 0.00103, 0.000394, 0.00008 | same |
| The same for abduction and for digits 3 to 5 | 0.05 and mostly no spring | own value for each joint | same |
| Fingertip contact | softness follows the mass of the finger | measured force against compression | Jindrich et al. 2003, 8 adults, index finger |
| Inertia of the phalanges | numerical floor | as in D1 | Binder-Markey and Murray 2017 |

**The supplied paper** (Kamper and Rymer 2001) confirms the three damping values that D1 had only second-hand. It also gives stiffness, 10 to 46 times the values above.

**Why are its values not used?** They answer another question:
- Kamper and Rymer moved the joint by fast random steps of ±2°. Muscle and tissue resist such steps much more.
- Tsakonas et al. released the finger and let it swing. Slow bending gives values of the same size: 0.0391 N m/rad for the MCP joint (Shi et al. 2020), 0.0193 and 0.0286 for the PIP joint (Li et al. 2006, second-hand; Dionysian et al. 2005, abstract). The fast steps give 0.38 and 0.34.
- The model moves fingers slowly and far, so it takes the second kind. The choice was made before any pinch run. The other kind was run as a comparison (`kamper`).

**D1 mixed the two kinds.** Its text now says so.

## 3. Checks of the values

- **The tables were copied by script.** For every person, the printed damping ratio agrees with the printed stiffness, damping and inertia. The 16 mean ratios equal the article's Table 5 within 0.0025.
- **The fingertip contact** repeats the measured curve within 9 % from 0.2 to 4 N, and gives the same compression for a light and a heavy finger.
- **Free swing.** The model has its own inertias, from another article, so this is a partly independent check:

| | Natural frequency | Damping ratio |
|---|---|---|
| People (means of the 16 joints) | 6.0 to 8.2 Hz | 0.56 to 0.69 |
| Model, new values | 3.6 to 8.8 Hz | 0.36 to 0.75 |
| Reference model | 0 to 1.5 Hz | 6 to 9 where there is a spring |

- 11 of 16 joints lie inside the range of the 23 people. The four MCP flexion joints and the PIP joint of the little finger are slower than the slowest person, by up to 19 %.
- **Armature was the hidden brake.** The old value (1e-4 kg m²) is 2 to 440 times the inertia of the joints themselves. It is now 1e-6.

## 4. Rest and speed

| | Reference model | New values |
|---|---|---|
| Resting hand after 4 s: MCP joints | 4° to 6° | 11° to 21° |
| PIP joints | 1° to 3° | 4° to 10° |
| DIP joints | 0° | 3° to 5° |
| Hand closing, time to half of the final angle: index MCP | 0.168 s | 0.082 s |
| index PIP | 0.219 s | 0.071 s |
| index DIP | 0.351 s | 0.090 s |

- Every task except `pinch` still passes. The force of `power_grip_proxy` rises from 273 N to 331 N. That is the model's number, not a measured grip.
- The closing time was not compared with a measured movement.

## 5. Pinch

**With the task's own controller** (same 400 draws as N3):

| Values | Runs | Criterion met | Median force |
|---|---|---|---|
| Reference model | 400 | 67 % | 0.68 N |
| New values and measured fingertip | 400 | **0 %** | 0.13 N |
| New joints only | 100 | 1 % | 0.23 N |
| Measured fingertip only | 100 | 7 % | 0.13 N |
| Kamper and Rymer's values and measured fingertip | 100 | 22 % | 1.85 N |

**Why it fails.** The controller is unstable; the grip is not weak. It pulls each joint to its target with 20 N m/rad, updated every 10 ms. Those gains were set on a finger with false inertia and damping. The real finger is too light for them: it beats between its joint limits at up to 353 rad/s, even with nothing to touch. (Added in D3: the beating is real, but the 1 ms step exaggerates its speed; see section 5 of the D3 report.)

**A gentler controller.** Its rules were written before it was first run with contact:
- **Gains:** both multiplied by 0.003, the largest factor tried that keeps every joint still without contact. No pinch force was looked at for this choice.
- **Pressing:** the wanted force (1 N, twice the criterion) is now an explicit input. A soft controller holds a posture; it does not press.

| Result of 400 runs, new values | |
|---|---|
| Force criterion met | **95 %** |
| Contact lost at some moment | 20 runs |
| Force, 5th / 50th / 95th percentile | 0.70 / 0.98 / 1.20 N |
| Index PIP joint ends straight (below 10°, target 53°) | **307 runs** |
| Criterion met and PIP not straight | **90 runs** |

- **So the force is right and the finger is wrong.** The task's criterion looks at force only and does not see this.
- In the recorded run the PIP joint straightens and the DIP joint bends to 70°, between 1.0 and 1.5 s after the start.
- With the same controller, in the recorded run, every joint stays within 9° of its target if only the joints or only the fingertip are new. It collapses when both are. **The cause was traced later, in D3** (`reports/D3/D3_REPORT.md`).
- **The reference pinch does not hold its posture either:** in the recorded run the index DIP joint ends 40° away from its target.
- A force near 1 N shows that the controller works. It says nothing about how hard people press.

## 6. What was changed after the first results

The first full run of the study used simpler rules for two things. Both gave wrong movement, so they were changed and everything was run again:

| | First version | Fault | Now |
|---|---|---|---|
| Spring = measured stiffness minus that of the model's relaxed muscles | muscles measured at 0° only | the little finger folded to 82° at rest, while `rest_neutral` passed | only what the muscles give in every posture is subtracted; that is nothing for all 16 joints |
| Joint limits | softness follows the inertia | joints went up to 22° beyond their range | stiffer setting, at most 4° for one moment when a finger hits its limit |

- A second rule for the spring was tried in between; it let the PIP joint of the little finger fold to 54°.
- **The first results were:** 7 of 8 tasks passed, `pinch` met its criterion in 0 of 400 runs (median 0.08 N), and the time step check passed (1.8°).
- Neither change was chosen by looking at pinch.
- Also added afterwards, as explanation only: the check of D1 below, the 0.25 ms runs in section 7, and the count of straight PIP joints.

**Correction of D1.** D1 said that its extra test gave the contact a fixed stiffness. That was wrong: the setting only made it about 8 times stiffer. With a contact that really does not depend on mass, the old and new inertias give the same pinch (7 % and 6 % of 100 runs, 0.13 and 0.12 N). So D1's conclusion holds: **the effect of inertia on pinch was a contact artefact.** One limit: few runs pass in either case.

## 7. Decision by the rules

| Rule | Result |
|---|---|
| All 8 tasks finite and without warnings, at 1 ms and 0.5 ms | met |
| Halving the time step changes no verdict, and no angle by more than 2° in tasks without contact | **not met:** 10.3° in `hand_closing` |
| No task that passed before fails | **not met:** `pinch` |
| Result | **not recommended; the patch stays optional** |

- The 10.3° last for three recorded moments (0.12 to 0.16 s), while the fingers hit their limits. The final posture is the same.
- 0.5 ms differs from 0.25 ms by at most 0.5° in all six tasks without contact. So **0.5 ms would be small enough**. It would take about four times the computing steps of the reference model.

## 8. Limits

- **One study** gives all stiffness and damping values. It calculated them with its own finger inertias.
- **Springs are linear and pull towards 0°.** The article does not print the angle at which the fingers rest.
- **The model's relaxed muscles add to the springs** in some postures. The sum can then exceed the measured stiffness, most for the little finger.
- **The thumb** keeps its old stiffness, damping and armature. Its fingertip uses the law of the index finger.
- **Up to two contact points act at once** in pinch. Their stiffnesses add up.
- **The contact of the hand with the cylinder is unchanged.** The article with a stiffness map of the hand (Pérez-González et al. 2013) could not be read.
- **`fingerprint_sha256` does not cover joint springs or contact settings** (`simulation/api.py`). Two models that differ only there get the same fingerprint. The scripts of this study use a stricter key. The API was not changed, because that would alter every stored fingerprint.

## 9. For the owner

- **Done since:** all three points below were taken up in D3 (`reports/D3/D3_REPORT.md`).
- **Not switched on:** the reference model, the recorded runs, the N3 bands and the viewer are the same as before.
- **Recommendation:** keep the patch off for now. The values are ready; what is missing is a pinch that holds its posture. The next step would be to find out why the index finger collapses, add posture to the criterion of the task, and set the time step to 0.5 ms.

## 10. Reproduction

```
.venv/Scripts/python.exe scripts/d2_derive_finger_dynamics.py
.venv/Scripts/python.exe scripts/d2_finger_dynamics.py
.venv/Scripts/python.exe scripts/d2_pinch_control.py
```

The last two take about 30 minutes together with three processes. Finished pinch runs are kept in `build/d2` (not in git).

The full test suite passes (419 tests, 37 of them new); ruff and mypy are clean. The tests change no file.
