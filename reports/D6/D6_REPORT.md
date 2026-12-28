# D6 — A Closing Time of 0.75 s for the Pinch

> **Decision, 2026-12-28:** the owner keeps 0.5 s and closes the question. The options in section 6 are left as they were written.

- **Date:** 2026-12-28. Asked for by the project owner: fix 0.75 s, test it on 400 runs, and adopt it only if it does better.
- **Rules:** `data/experiments/pinch_start_v2.yaml`, written before the first run of 0.75 s on draws 100 to 399 and not changed since.
- **Evidence:** `reports/D6/pinch_time.json`.
- **Status:** **not adopted.** The pinch keeps 0.5 s. No task, band or recording was changed.

## 1. Main results

1. **0.75 s passed more runs:** 398 of 400, against 383 for 0.5 s.
2. **Most of the difference comes from the first 100 draws,** which had raised the question in D5 and so cannot test it. On the 300 new draws it is 298 against 293.
3. **There, 0.75 s repaired 6 runs and lost 1.** If both times were equally good, a result at least this clear would come up in 6 of 100 such tests (p = 0.0625). The rule allowed 5 of 100.
4. **So one of four rules is not met, by the smallest possible margin.** One lost run fewer, or one repaired run more, would have met it.
5. **This does not show that both times are equally good.** Only 7 runs of 300 were left to repair, so the test could hardly show more.

## 2. What was compared

- **Only the closing time differs:** the target reaches the pinch posture after 0.5 s or 0.75 s. Pressing begins at 0.5 s in both cases.
- **Same draws:** run by run, both times have the same stiffness, damping and strength (`data/experiments/uncertainty_v2.yaml`).
- **The 400 runs of 0.5 s are those of D5.** Two of them were repeated and are bit-identical.

## 3. The rules

| Rule | 0.5 s | 0.75 s | Met |
|---|---|---|---|
| 1. New draws (300): more runs pass, p at most 0.05 | 293 | 298 (6 repaired, 1 lost, p = 0.0625) | **no** |
| 2. All draws (400): more runs pass | 383 | 398 | yes |
| 3. All draws: at least as many pass and stay within 20° of the moving target | 283 | 393 | yes |
| 4. No run stops early or raises a solver warning | 0 | 0 | yes |

**The limit of 5 of 100 is not the owner's.** The owner asked for "better". The limit was added when the rules were written, so that chance alone would not change the task. It was not loosened afterwards.

## 4. Reported, but not part of the decision

| | 0.5 s | 0.75 s |
|---|---|---|
| Runs in which an index joint goes beyond 88° | 2 | 0 |
| Largest distance from the moving target: median, 95th percentile | 19.4°, 41.7° | 17.1°, 17.5° |
| Joints of the pinch without an uncertainty band | 7 | 1 |
| Recorded run (D5): force, posture error | 1.11 N, 8.5° | 1.11 N, 8.5° |
| Mean force, lowest to highest (first 100 draws, D5) | 0.92 to 1.14 N | 1.08 to 1.12 N |

- **The clearest difference is on the way, not at the end.** On the 300 new draws, 294 runs at 0.75 s pass and stay near the moving target, against 209 at 0.5 s. This was seen after the runs. The rules used this number only as a safeguard, so it is a hint, not the test.
- **The force was not stored for all 400 runs,** only for the first 100.

## 5. The two runs that miss at 0.75 s

| Draw | Index MCP stiffness against the mean | At 0.5 s | Mean force | Largest posture error in the last 0.5 s (limit 20°) |
|---|---|---|---|---|
| 162 | 0.98 | passes | 1.22 N | 28.2° |
| 275 | 0.77 | misses too | 0.93 N | 38.0° |

- **Draw 162** does not settle in time: the index DIP joint is 28° off at 1.7 s and 3° off at 2 s.
- **Draw 275** collapses at both closing times.
- **Neither has a very soft index MCP joint.** That was the main cause at 0.5 s, where 16 of 17 missed runs are among the 80 softest. All 16 pass at 0.75 s.

## 6. Open, for the owner

- **A test on new draws** can settle it. Runs of these 400 draws cannot be used again for it. If the rates stay as they were on the 300 new draws, a test on 600 more draws would come out clear in about 8 of 10 cases; a test on 300, as here, only in 4 of 10. 600 draws are 1200 runs, about one hour.
- **Choosing 0.75 s for another reason** is possible, because the closing time is a task setting and not a measured value. It would then be a choice, not a result of this test, and should be recorded as such.
- **Keeping 0.5 s** needs nothing.

## 7. Limits

- **Neither time is measured.** More passed runs do not make a closing time more human.
- **Only two times were compared,** with one controller and one friction setting that has no source.
- **The varied runs cover only the published spreads** of stiffness, damping and strength (`reports/N3/N3_REPORT.md`).

## 8. Reproduction

```
.venv/Scripts/python.exe scripts/d6_pinch_time.py
```

About 40 minutes for both times. Finished runs are kept in `build/d6` (not in git).

**Tests on 2026-12-28:** 478 pass, in three parts, 11 of them new. ruff and mypy are clean. The tests change no file of the project.
