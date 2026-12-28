# N3 — Uncertainty Bands of the Joint Curves

> **Note, 2026-12-26:** This is version 1 of the study, for reference model v1, and is left as it was written. Its evidence is `reports/N3/v1/uncertainty_summary.json`; repeat it with `scripts/n3_uncertainty.py --v1`. The bands in the viewer now come from version 2: `reports/N3/N3_REPORT.md`.

- **Date:** 2026-12-25
- **Plan:** `docs/NEXT_RELEASE_PLAN.md`, N3. The owner approved N2 and started N3 on 2026-12-25.
- **Rules:** `data/experiments/uncertainty_v1.yaml`, written before the first run and not changed since.
- **Evidence:** `reports/N3/uncertainty_summary.json`; bands in `godot_app/data/uncertainty/`.
- **Status:** done; approved by the owner on 2026-12-26.

**What a band is:** the angles between which 90 % of 400 repeated runs lie, when stiffness and strength vary as published between people. **It is not a confidence interval of a real hand.** Everything without a published spread is fixed.

Screenshots: [wrist](screenshots/wrist_flexion_extension.png), [forearm at rest](screenshots/rest_forearm_rotation.png), [a joint without a band](screenshots/no_band_not_converged.png).

## 1. Main results

1. **Body size matters most.** The strength shared by all forearm muscles is the strongest driver of 51 of the 59 joint bands that reach 10°.
2. **Strength changes when, not where, the fingers stop bending.** In closing, opening and thumb opposition the flexion bands reach 40° to 69° on the way but end within 0.5°, because every run ends at the joint limits.
3. **Pinch is not robust.** Only **67 %** of the runs meet the task's force criterion (section 4).
4. **The little finger has no stable sideways position when the hand opens.** It ends spread to its limit in 338 of 400 runs and at the opposite limit in 42. The model has no passive stiffness in that direction (assumption S9), so a small change of strength decides.
5. **One band is withheld:** MCP flexion of the little finger in the grip did not converge, so the viewer shows none.

| Task | Runs that meet the task's criteria | Widest band | At the end of the task |
|---|---|---|---|
| Hand closing | 100 % | 69° (ring DIP, 0.40 s) | 0.1° (all joints: below 0.6°) |
| Hand opening | 100 % | 40° (middle PIP, 0.38 s) | 0.1° (but 30° for little finger abduction) |
| Thumb opposition | 100 % | 61° (index DIP, 0.50 s) | 0.1° (all joints: below 0.4°) |
| Pinch | **67 %** | 28° (index PIP) | 28° |
| Power grip (proxy) | 100 % | 91° (little finger DIP) | 91° |
| Rest | 80 % | 21° (forearm rotation) | 21° |
| Wrist flexion-extension | 100 % | 34° (wrist flexion, 1.52 s) | 6° |
| Wrist deviation | 100 % | 23° (wrist flexion) | 23° |

- **Rest:** the runs that miss the criterion have low forearm stiffness. They settle more slowly than the 4 s the task allows. The criterion is about settling, not about posture.
- **Grip, little finger DIP:** the finger either stays nearly straight at its end joint or curls to the limit, depending on the ratio of the deep to the superficial flexor. At the end 229 runs are below 10°, 150 above 80° and only 21 between. The band covers both outcomes, so its middle is not a likely posture.
- **Timing is not physiological** in this model (hand inertias are numerical floors), so the widths on the way say how sensitive the model is, not how people differ.

## 2. What varies

22 spreads, each read from its source file by the code:

| Quantity | Relative SD | Source |
|---|---|---|
| Wrist stiffness: flexion, deviation | 35 %, 35 % | Formica et al. 2012, 10 adults |
| Forearm rotation stiffness | 55 % | Formica et al. 2012 |
| Index MCP stiffness | 15 % | Shi et al. 2020, 4 adults |
| Peak force of 17 forearm muscles | 25–51 % | PCSA from Holzbaur et al. 2007, MRI of 10 living adults |
| Specific tension of the six added hand muscles | 20 % | O'Brien et al. 2010, quadriceps |

**The muscle source is new in this step.** Without it the study would have varied only four stiffnesses and six small muscles, and the bands would have been misleadingly narrow. Its Table 2 was checked with three text extractions and by arithmetic in every row.

**Muscles do not vary independently.** The source found that a larger person has larger muscles throughout. So all forearm muscles share one body-size factor, and each keeps a smaller part of its own, taken from the published spread of its share of the total.

## 3. What does not vary

The full list with reasons is in the rules file. The most important:
- **Muscle paths and moment arms.** A spread is published for the wrist, but the model has no such parameter: moment arms follow from geometry.
- **The hand's own muscles in the source model** (lumbricals, interossei, opponens): placeholder forces, no range in the retrieved sources.
- **Stiffness of MCP 3–5 and the thumb:** estimated or assumed values, so there is no measured spread.
- **Muscle curves, damping, inertia, and the excitation of each task.**

## 4. Why pinch misses its criterion

This analysis was made after the results were seen. It is exploratory.

| Body size alone (SD from the mean) | −2 | −1 | 0 | +0.5 | +1 | +2 |
|---|---|---|---|---|---|---|
| Mean pinch force, last 0.5 s | 1.21 N | 1.20 N | 1.17 N | 0.52 N | 0.49 N | 0.20 N |
| Criterion (at least 0.5 N, contact kept) | met | met | met | met | missed | missed |

- **The force drops to less than half between 0 and +0.5 SD.** So the contact has two regimes, and the recorded run (0.80 N) lies close to the switch.
- **Stronger muscles give a weaker pinch here.** That is a property of this contact and controller, not a statement about people. Its cause was not traced further.
- **In the 131 runs that missed,** the force was 0.17 to 0.49 N (median 0.32 N). Contact was lost at some moment in only 2 of them.
- **Consequence:** "pinch passes" holds for the recorded parameters only. The limitations now say so.
- **Added on 2026-12-26:** D1 found that contact softness that follows the finger's mass, and joint damping without a source, both influence this result (`reports/D1/D1_REPORT.md`). With measured stiffness, damping and fingertips the same controller fails in all 400 runs (`reports/D2/D2_REPORT.md`).

## 5. Checks

| Check | Limit fixed in advance | Result |
|---|---|---|
| Every varied parameter cites its spread | — | 22 of 22, read from the source files; a joint without a measured spread is refused by the code |
| Convergence: outer percentiles from 200 runs vs 400 | 1° or 10 % of the band's width | 183 of 184 joint bands pass; the other is withheld |
| Failed runs | ≤ 1 % | 0 of 3200, and 0 of 800 in the shape check |
| All factors equal to one | recorded task reproduced exactly | bit-identical |
| Repeat from the seed | — | One task repeated in full with another split of the work: 400 runs bit-identical |
| Recorded curve inside its band | — | at least 91 % of the time for every joint whose band reaches 0.5° |
| Full test suite | — | 347 pass; ruff and mypy clean |
| Viewer shows a band only for the exact model it was computed with | — | tested, with a refused case |

**Shape of the spread:** the sources give mean and SD, not the shape. With a normal instead of a log-normal shape the band edges move by up to 7° (forearm rotation at rest, band 21°) and 7° (wrist flexion, band 34°). **Read the edges as approximate.**

## 6. Limitations

- **A lower bound:** the band leaves out every parameter without a published spread, and all errors shared by the runs.
- **A narrow band does not mean a curve is right.** No measured motion was compared with these curves.
- **Strength follows muscle size** with the same specific tension in everyone. The spread comes from one group of ten people aged 24 to 37, men and women together; the mean forces come from another source.
- **A larger person also has longer bones and moment arms.** The model's skeleton stays the same size, so this is not a simulation of small and large people.
- **Two stiffness directions were taken to vary together,** which is the widest case.
- **The band is per time point.** A single run need not follow its edges.
- **Pinch uses a controller that knows each run's parameters.** Its spread would be larger with a fixed controller.

## 7. Viewer

The band lies behind the curve in the joint plot, with a line that says what it covers. **Uncertainty** switches it off, and hovering shows its edges. There is none in live mode, for a run of another model version, or for a joint that did not converge, and the line says so.

## 8. Reproduction

```
.venv/Scripts/python.exe scripts/n3_uncertainty.py
```

About 20 minutes on an ordinary laptop with three processes. Finished tasks are kept in `build/n3` (not in git) and are not run again unless the rules or the model change.
