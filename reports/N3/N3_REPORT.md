# N3 — Uncertainty Bands of the Joint Curves, Version 2

- **Date:** 2026-12-27. Computed again because the reference model changed (`reports/D4/D4_REPORT.md`).
- **Rules:** `data/experiments/uncertainty_v2.yaml`, written before the first run of this version and not changed since.
- **Evidence:** `reports/N3/uncertainty_summary.json`; bands in `godot_app/data/uncertainty/`.
- **Updated on 2026-12-28 for the pinch only:** its start is gradual now (`reports/D5/D5_REPORT.md`). Its earlier bands are in `reports/D4/pinch_bands_d4.json`. The other seven tasks are unchanged.
- **Version 1,** for the earlier model: `reports/N3/v1/N3_REPORT.md`.

Screenshots: [a passive finger at rest](screenshots/rest_little_finger.png), [the index finger in the pinch, no band](screenshots/pinch_no_band.png).

**What a band is:** the angles between which 90 % of 400 repeated runs lie, when stiffness, damping and strength vary as published between people. **It is not a confidence interval of a real hand.** Everything without a published spread is fixed.

## 1. Main results

1. **Pinch is much more robust, but not safe.** **96 %** of the runs meet both criteria, force and posture (92 % before its start was made gradual). In version 1, 67 % met the force, and the posture was not checked.
2. **The springs of the fingers now matter most.** The stiffness of a finger joint is the strongest driver of 64 of the 108 joint bands that reach 10°. Body size is the strongest driver of 34 of the 108 joint bands that reach 10° (version 1: 51 of 59).
3. **Passive fingers spread widely.** At rest and in the wrist and thumb tasks, the fingers hang on their springs. Their bands are 38° to 44° wide on the way and 9° to 39° at the end.
4. **More bands are withheld.** 153 of 184 joint bands pass the convergence rule (version 1: 183). The viewer shows none for the other 31; 11 of them belong to the grip and 7 to the pinch.
5. **The assumed shape of the spread matters more than before.** With a normal instead of a log-normal shape, band edges of some fingers move by up to 46° (section 5). The edges of passive fingers are therefore rough.

| Task | Runs that meet the criteria | Widest band | Widest at the end | Joints without a band |
|---|---|---|---|---|
| Hand closing | 100 % | 42° (middle DIP, 0.16 s) | 2° | 0 of 23 |
| Hand opening | 100 % | 31° (little finger MCP, 0.06 s) | 12° (index, sideways) | 1 |
| Thumb opposition | 100 % | 44° (index PIP, 0.12 s) | 25° (little finger MCP) | 2 |
| Pinch | **96 %** | 31° (index DIP, 0.70 s), not shown | 3° (thumb CMC), not shown | 7: 4 of the index finger, 3 of the thumb |
| Power grip (proxy) | 100 % | 85° (little finger MCP, 0.50 s), not shown | 83° (same), not shown | 11 |
| Rest | 83 % | 40° (little finger MCP, 0.20 s) | 26° (same) | 2 |
| Wrist flexion-extension | 100 % | 40° (middle DIP, 1.68 s) | 39° (little finger MCP), not shown | 5 |
| Wrist deviation | 100 % | 38° (little finger MCP, 0.22 s) | 24° (wrist flexion) | 3 |

- **Pinch:** the index finger and most thumb joints have no band. 4 % of the runs end in another posture, and the band leaves out 5 % at each side. In the first 200 runs 6 % did, so the edge jumps from one posture to the other. The narrow width at the end therefore hides these runs.
- **Grip:** the little finger either curls to its limit at the MCP joint (81 of 400 runs) or stays below 56° there. All runs still meet the force criterion of the task, which does not look at posture.
- **Hand opening:** the little finger ends at its outer side limit in 389 runs and at the inner one in 10. In version 1 this was 338 and 42; the measured sideways spring helps, but does not decide it.
- **Wrist flexion-extension:** the wrist flexion itself has no band. Its edges still moved by 5.4° between 200 and 400 runs, and its width of 37° allows 3.7°.
- **Rest:** the runs that miss have low forearm stiffness (median 0.46 times the mean; the others 0.96). They settle more slowly than the 4 s the task allows.

## 2. What varies

53 spreads, each read from its source file by the code:

| Quantity | Relative SD | Source |
|---|---|---|
| Wrist stiffness: flexion, deviation | 35 %, 35 % | Formica et al. 2012, 10 adults |
| Forearm rotation stiffness | 55 % | Formica et al. 2012 |
| **New:** stiffness of the 16 finger joints | 32–66 % | Tsakonas et al. 2023, 23 people |
| **New:** damping of the 16 finger joints | 33–55 % | same |
| Peak force of 17 forearm muscles | 25–51 % | PCSA from Holzbaur et al. 2007, MRI of 10 living adults |
| Specific tension of the six added hand muscles | 20 % | O'Brien et al. 2010, quadriceps |

- **Finger joints do not vary one by one.** In the measured people, stiff fingers are stiff in all joints and have more damping too. The draws keep that pattern: they mix the 23 people instead of drawing each joint alone.
- **Muscles share one body-size factor,** as in version 1. Fingers and muscles are drawn independently, because no source relates them.

## 3. What does not vary

The full list with reasons is in the rules file. The most important:
- **Muscle paths and moment arms:** they follow from geometry, which no source gives a spread for.
- **The hand's own muscles in the source model:** placeholder forces.
- **Thumb stiffness:** an assumed value.
- **Finger inertia, muscle curves, and the excitation of each task.**
- **Friction and contact settings:** numerical settings. For the pinch they matter more than anything varied here (D3).

## 4. Why some pinches miss

This analysis was made after the results were seen. It is exploratory.

- **In the 17 runs that missed,** the force was enough (0.60 to 1.05 N). Contact was lost in 0 of them. They missed the posture: the index finger ends too bent at the MCP joint (median 56° instead of 37°) and too straight at the PIP joint (15° instead of 48°).
- **A soft index MCP joint is the main cause.** Sorted by the stiffness of this joint:

| Stiffness against the mean | 0.41–0.71 | 0.72–0.87 | 0.87–1.01 | 1.01–1.27 | 1.27–2.38 |
|---|---|---|---|---|---|
| Missed, of 80 runs each | **16** | 1 | 0 | 0 | 0 |

- **Changing only this joint** (spring and damping together) confirms it: the pinch misses at 0.5 and 0.6 times the mean and passes from 0.7 on.
- **It is not the whole cause.** Four of five runs in the softest group still pass.
- **Strength no longer decides.** With body size alone from −2 to +2 SD, the force stays at 1.11 N and the posture error at 8.3° to 8.5°. In version 1 the pinch failed from +1 SD on.
- **The start mattered.** While the target still jumped, 32 runs missed instead of 17, on the same draws. Now the start of the missed runs differs little: 61° at the MCP joint after 0.5 s, against 54° in the others (medians). Most of them collapse once the pressing has begun.
- **The closing time matters too.** On the same draws, 2 runs miss if the target arrives after 0.75 s instead of 0.5 s. The difference on new draws was not clear enough to change the task (`reports/D6/D6_REPORT.md`).

## 5. Checks

| Check | Limit fixed in advance | Result |
|---|---|---|
| Every varied parameter cites its spread | — | 53 of 53, read from the source files |
| Convergence: outer percentiles from 200 runs against 400 | 1° or 10 % of the band's width | 153 of 184 joint bands pass; the other 31 are withheld |
| Failed runs | ≤ 1 % | 0 of 3200, and 0 of 1200 in the shape check |
| All factors equal to one | recorded task reproduced exactly | bit-identical |
| Recorded curve inside its band | — | at least 94 % of the time for every joint |
| Viewer shows a band only for the exact model it was computed with | — | tested, with a refused case |

**Shape of the spread:** the sources give mean and SD, not the shape. Three tasks were repeated with a normal shape. The largest move of a band edge:

| Task | Largest move | Joints that move by more than 10° |
|---|---|---|
| Hand closing | 10° (ring DIP, band 36°) | 1 of 23 |
| Rest | 35° (little finger MCP, band 40°) | 4 of 23 |
| Wrist flexion-extension | 46° (little finger MCP, band 39°) | 4 of 23 |

- **Why:** with an SD of up to 66 %, a normal shape gives some springs almost no stiffness (the floor is 5 % of the mean), and such a finger falls to its limit. The log-normal shape does not.
- **What to conclude:** the lower and upper edges of passive fingers depend on an assumption no source settles. Read them as an order of magnitude.

## 6. Limitations

- **A lower bound:** the band leaves out every parameter without a published spread, and all errors shared by the runs.
- **A narrow band does not mean a curve is right.** No measured motion was compared with these curves.
- **The finger data come from one study** of relaxed hands and small movements.
- **Strength follows muscle size** with the same specific tension in everyone. The model's skeleton stays the same size, so this is not a simulation of small and large people.
- **The band is per time point.** A single run need not follow its edges.
- **Pinch uses a controller that knows each run's parameters.** Its spread would be larger with a fixed controller.

## 7. Reproduction

```
.venv/Scripts/python.exe scripts/n3_uncertainty.py
.venv/Scripts/python.exe scripts/n3_uncertainty.py --v1
```

About 1.5 hours on an ordinary laptop with three processes and other work beside it. Finished tasks are kept in `build/n3` (not in git) and are not run again unless the rules, the task or the model change.
