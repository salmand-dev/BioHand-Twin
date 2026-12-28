# D5 — A Gradual Start of the Pinch

> **Note, 2026-12-28:** The open question of section 5 was tested afterwards on all 400 draws: `reports/D6/D6_REPORT.md`. 0.75 s passed more runs, but it did not meet the rule fixed in advance, so 0.5 s stays. The rest of this report is left as it was written.

- **Date:** 2026-12-28. Decided by the project owner together with the approval of D4.
- **Rules:** `data/experiments/pinch_start_v1.yaml`, written before the first run with a moving target and not changed since.
- **Evidence:** `reports/D5/pinch_start.json`; the 400 varied runs are in `reports/N3/uncertainty_summary.json`.
- **Status:** adopted for the task `pinch`. The reference model and the other seven tasks are unchanged. Published in 0.2.0.

Screenshot: [the index finger in the new pinch](screenshots/pinch_start.png).

## 1. Main results

1. **The jerk is gone in the recorded pinch.** The index finger no longer shoots to its joint limits. Its highest joint speed falls from 1940 to 281 degrees per second.
2. **The result of the pinch is the same:** 1.11 N, index finger within 8.5° of its target.
3. **The start no longer depends on the time step.** Halving the step changed joint angles by up to 74.6° before; now by 0.10°.
4. **Fewer varied runs miss.** With published spreads between people, 383 of 400 runs pass (96 %); in D4 it was 368 (92 %). An index joint reaches its limit in 2 runs instead of 284.
5. **Fewer joints have an uncertainty band:** in the pinch, 7 are withheld instead of 4 (section 4).
6. **A slower closing may be better.** 0.5 s was used because the rules fixed in advance say so. But 0.75 s passed in 100 of 100 varied runs, against 90 of 100 for 0.5 s. Changing to it is the owner's decision (section 5).

## 2. What was changed

- **Before,** the controller asked for the whole way at once. The light index finger closed to 90° in all three joints within 0.14 s and then opened to the pinch.
- **Now** the target moves from the starting posture to the pinch posture and arrives after 0.5 s.
- **The shape is published:** the minimum angular jerk curve, equation 12 of Friedman and Flash (2009). Of three models, it described the index finger best when 4 people reached for objects (`data/sources/finger_grasp_trajectory.yaml`).
- **The time is not.** No measured time for closing a pinch was found. 0.5 s was tried first because the task starts to press at 0.5 s, so the finger arrives and then presses.
- **Everything else is the same:** gains, wanted force, contact, friction and success criteria.

The setting is `target_reached_at_s` in `data/experiments/tasks/pinch.yaml`. Without it, the controller works exactly as before. The pinch of D4 is kept in `data/experiments/archive/d4/pinch.yaml`.

## 3. The arrival times against the rules

| | At once (D4) | **0.5 s** | 0.75 s | 1 s |
|---|---|---|---|---|
| Mean force in the last 0.5 s | 1.11 N | 1.11 N | 1.11 N | 1.10 N |
| Posture error in the last 0.5 s | 8.5° | 8.5° | 8.5° | 8.6° |
| Rule 1: task met, repeat identical | yes | yes | yes | yes |
| Rule 2: distance from the moving target, at most 20° | 53° | 19° | 17° | 19° |
| Rule 3: change at 0.25 ms before contact, at most 2° | 74.6° | 0.10° | 0.06° | 0.06° |
| Rule 4: varied runs that pass, at least as many as D4 | 88 of 100 | 90 of 100 | 100 of 100 | 99 of 100 |
| Reported: varied runs that also keep rule 2 | 0 | 74 | 99 | 84 |

- All three times meet all rules. The rules take the first in the order 0.5, 0.75, 1 s.
- **0.5 s keeps rule 2 only just** (19.2° of 20°). The index MCP joint first lags behind and then goes 14° too far.
- In the D4 column, the 53° are at the very start: the target is there at once and the finger is not.

## 4. The recorded run and the 400 varied runs

| | D4 | D5 |
|---|---|---|
| Largest angle of index MCP, PIP, DIP | 90°, 90°, 90° | 59°, 62°, 51° |
| Highest speed of an index joint | 1940°/s | 281°/s |
| Highest kinetic energy | 36.7 mJ | 0.7 mJ |
| Furthest beyond a joint limit | 3.3° | 0.01° |
| First contact | 0.70 s | 0.76 s |
| **Of 400 varied runs:** pass | 368 | 383 |
| An index joint goes beyond 88° | 284 | 2 |
| Pass and stay within 20° of the moving target | 0 | 283 |

Speeds come from frames 20 ms apart; the true peaks are higher.

- **The runs that still miss** are again those with a soft index MCP joint: 16 of the 17 are among the 80 softest. All hold the contact, and all miss the posture. 15 of them now go wrong after 0.5 s, when the pressing has begun, not at the start.
- **283 of 400 also follow the moving target.** Another 100 pass but are more than 20° off on the way. In 73 of these the index MCP joint lags behind the target, at about 0.3 s. So the start is calm, not exact.
- **Why more bands are withheld:** a band ends at the 5th and 95th percentile, and 4 % of all runs collapse. In the first 200 runs it was 6 %. So the edge jumps between the good and the collapsed runs, and the rule fixed in N3 withholds such a band. This now includes three thumb joints, which move with the index finger.

**Sensitivity:** of the 12 changes tested in P8, still only MuJoCo's default friction makes the pinch fail (0.72 N, 53° off target). The gradual start does not remove the need for the friction setting without a source.

## 5. Open: 0.75 s instead of 0.5 s

- **For it:** 100 against 90 of the same 100 draws pass, and in the recorded run the finger goes at most 1° too far instead of 14°.
- **Against choosing it now:** the numbers were known when the idea came up. Picking the best of three after the fact makes a result look better than it is.
- **A fair test** is possible: fix 0.75 s now, then run all 400 draws, of which 300 have not been used for it. About 15 minutes.

## 6. The viewer: a band belongs to one version of a task

- **Found on the way:** the viewer matched a band with a run by the model only. The controller is not part of the model, so the new band would have been drawn over an old recording of the pinch.
- **Now** a run and its band both name the task settings, and the viewer refuses a band that does not match. Old recordings of the pinch show no band until they are recorded again.
- **The other seven bands** do not name the settings yet. They get the name when they are computed again.

## 7. Limits

- **Smooth is not human.** No simulated pinch was compared with a measured one.
- **The curve was measured for the index finger while reaching.** Here it also moves the thumb, and the hand starts at rest.
- **The closing time is a choice.** The share of runs that pass depends on it.
- **The success criteria still look only at the last 0.5 s.** The distance from the moving target is recorded for every run (`course_error`) but does not count.
- **The controller is still a technical one:** it reacts every 2 ms without delay and knows the parameters of each run.

## 8. Reproduction

```
.venv/Scripts/python.exe scripts/d5_pinch_start.py
.venv/Scripts/python.exe scripts/p5_run_tasks.py --task pinch
.venv/Scripts/python.exe scripts/p6_reproducibility.py --task pinch
.venv/Scripts/python.exe scripts/p8_sensitivity_performance.py --task pinch
.venv/Scripts/python.exe scripts/n3_uncertainty.py --task pinch
```

With `--task`, the results of the other tasks are kept. They are identical to those of D4.

**Tests on 2026-12-28:** 467 pass, in three parts. ruff and mypy are clean. The tests change no file of the project.
