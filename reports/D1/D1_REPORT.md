# D1 — Finger Dynamics: Published Inertia and Damping

> **Note, 2026-12-26:** This report compares against reference model v1, which was the reference model when it was written. See `reports/D4/D4_REPORT.md` for the model used since 2026-12-26.

- **Date:** 2026-12-26. Started at the owner's request after N3 was approved.
- **Rules:** `data/experiments/finger_dynamics_v1.yaml`, written before the first run with the new values and not changed since.
- **Evidence:** `reports/D1/finger_dynamics.json`, `reports/D1/source_checks.json`.
- **Status:** the new values are in patch `finger_dynamics_v1`. **The patch is optional and off**, because two tasks no longer pass with it. The rules leave that decision to the owner.

> **Corrected on 2026-12-26, after D2** (`reports/D2/D2_REPORT.md`). No number of this study changed; three statements did:
> 1. The follow-up in section 4 did **not** give the contact a fixed stiffness. The setting made it about 8 times stiffer, but its stiffness still follows the mass of the bodies.
> 2. The damping values were confirmed in a paper by the same group (Kamper and Rymer 2001, Table I, 6 adults), supplied by the owner. They belong to **fast steps of ±2°**. Slow and free movement gives values 14 to 100 times smaller. D1 combined them with a stiffness from slow bending, so it mixed two kinds of measurement.
> 3. The armature (1e-4 kg m²) stayed 2 to 440 times larger than the inertia of the joints themselves. So "inertia hardly matters" in section 1 holds only with that armature.

## 1. Main results

1. **The old values were far from published ones.** The phalanx inertias are 28 to 2149 times too large, and the damping of the finger joints is 3.5 to 6 times too high.
2. **Damping sets the speed of the fingers; the inertia of the bones hardly matters** (with the old armature, see the correction above). With both new values the index finger closes 29 to 42 % sooner (section 3).
3. **Pinch gets worse.** Runs that meet its criterion fall from **67 %** to **37 %** (section 4).
4. **The resting hand no longer settles in 4 s.** The middle finger joints sink to 19° to 32° and still move, because they have no passive stiffness in the model (section 5).
5. **So both tasks passed partly because of values without a source.** The high damping hid a missing stiffness and steadied the pinch.

## 2. The values

| Quantity | Old value | New value | Source |
|---|---|---|---|
| Inertia of the 12 finger phalanges | 1e-4 kg m² each (a numerical floor) | 4.7e-8 to 3.5e-6 kg m² (largest axis) | Binder-Markey and Murray 2017, Table 1 |
| Their mass | 1 to 10 g | 1.8 to 19.3 g | same |
| Their centre of mass | at the joint | inside the bone | same |
| Damping of MCP, PIP, DIP (flexion) | 0.05 N m s/rad each | 0.0142, 0.0105, 0.0081 | Kamper et al. 2002, Table 2 |

**Checks of the inertia table** (`source_checks.json`):
- Two independent transcriptions agree in all 20 rows.
- The masses add up to 0.5818 kg; the hand of this model's own source (MoBL-ARMS) has 0.5819 kg.
- Every bone is nearly round about its long axis, as it should be. A wrong digit would break this.
- The centres of mass lie 1.5 to 5.2 mm from the centres of this model's bones, so the coordinate frames match. The little finger fits least: its axis is turned by 14° to 16°.

**Evidence level:**
- **Inertia:** parameters of a published model that shares the mass of one hand among its bones. They are not measurements of single fingers.
- **Damping:** measured on relaxed index fingers. **I could read only the abstract of the article.** The numbers came from two citations that agree: a proposal to the MyoSim project, and arXiv:2505.24860. A 2001 paper by the same group, read later, prints the same three values: 6 healthy adults, fast random steps of ±2°; no spread is given.
- **Digits 3 to 5** take the index finger's damping. This is an estimate.

**Not changed:** thumb, MCP abduction, wrist and forearm (no measured damping found); carpals and metacarpals (one rigid block); armature (a numerical setting).

## 3. Finger speed

Hand closing, index finger. Time to half of the final angle:

| Joint | Old values | New inertia only | New damping only | Both |
|---|---|---|---|---|
| MCP | 0.168 s | 0.162 s | 0.130 s | 0.119 s |
| PIP | 0.219 s | 0.213 s | 0.144 s | 0.127 s |
| DIP | 0.351 s | 0.346 s | 0.241 s | 0.225 s |

- The final angles change by less than 1°, because the fingers end at their joint limits.
- **This timing is better founded, but not validated.** It was not compared with a measured movement, and the activation is chosen, not measured.

## 4. Pinch

The 400 runs of N3 were repeated with the same draws, so each run can be compared with itself.

| Values | Criterion met | Median force | Passed before, fails now | Failed before, passes now |
|---|---|---|---|---|
| Old | 67 % | 0.68 N | — | — |
| New inertia only | 6 % | 0.19 N | 245 | 0 |
| New damping only | 72 % | 0.64 N | 78 | 95 |
| Both | **37 %** | 0.45 N | 150 | 29 |

**Why?** This part was done after the results were seen, on the first 100 draws. The contact was made about 8 times stiffer (MuJoCo `solref` -2e4, -200). MuJoCo scales the contact softness with the mass of the bodies, with this setting too.

| Values | Criterion met, default contact | Criterion met, stiffer contact |
|---|---|---|
| Old | 73 % | 97 % |
| New inertia only | 7 % | 79 % |
| New damping only | 63 % | 13 % |
| Both | 42 % | 17 % |

- **The effect of inertia is mostly a contact artefact.** Lighter fingers get a softer contact, so the pinch weakens. With a stiffer contact most of the loss disappears.
- **Damping is a separate problem.** With a stiffer contact and the new damping, pinch fails in most runs. The controller was set up with the old damping. D2 traced how it fails: the controller becomes unstable.
- The stiffer setting is a numerical test value, not measured tissue. D2 uses a measured fingertip.

## 5. The resting hand

- With the new values the PIP joints sink to 19° to 32° within 4 s (old: 1° to 3°) and still move at 0.11 rad/s. The limit is 0.05 rad/s.
- **Two old errors hid this:** the weight of each phalanx acted at its joint, so it did not bend that joint, and the high damping slowed the rest.
- **The missing piece is passive stiffness of PIP and DIP** (assumption S9). D2 adds it, and the hand settles.

## 6. Decision by the rules

| Rule | Result |
|---|---|
| All tasks finite and without warnings, at 2 ms and 1 ms | met |
| Halving the timestep changes no verdict, and no angle by more than 2° in tasks without contact | met (largest change 0.6°) |
| No task that passed before fails | **not met:** `pinch` and `rest_neutral` |
| Result | **the patch stays optional until the owner decides** |

- **Contact tasks became more sensitive to the timestep.** In the grip, one little finger joint changes by 43° at 1 ms (old values: 5° at most). The rule exempts tasks with contact, so this did not count.
- **Armature** (1e-4 against 1e-5, at 0.5 ms) moves the half-way times by 9 ms at most.
- No value was adjusted to improve a result.

**Recommendation at the time** (carried out in D2): do not switch the patch on yet. First add the two missing pieces, both from measurements:
1. Passive stiffness of PIP and DIP.
2. Contact stiffness of the finger pads. Measurements exist for 39 points of the hand in 20 people (Pérez-González et al. 2013, https://repositori.uji.es/xmlui/handle/10234/87609); that article could not be read, and D2 uses another source.

Then repeat this study and set up the pinch controller again.

## 7. What did not change

The reference model, the recorded runs, the N3 bands and the viewer are the same as before. N3's 67 % for pinch was obtained with the old values.

## 8. Reproduction

```
.venv/Scripts/python.exe scripts/d1_derive_finger_dynamics.py
.venv/Scripts/python.exe scripts/d1_finger_dynamics.py
```

The full test suite passes (382 tests, 35 of them new); ruff and mypy are clean.
The second takes about 30 minutes with two processes on a busy laptop. Finished pinch runs are kept in `build/d1` (not in git).
To use the patch in a task, list it under `patches` in the task configuration, after the six default patches.
