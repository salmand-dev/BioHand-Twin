# D3 — Why the Index Finger Collapses in Pinch, a Posture Criterion, and a Step of 0.5 ms

> **Note, 2026-12-26:** This report compares against reference model v1, which was the reference model when it was written. The patch, the time step and the pinch settings it tested were adopted on the same day: `reports/D4/D4_REPORT.md`. The solver was made faster afterwards, which changes activations by at most 4e-15. A collapsing finger multiplies even that: in one repeated run the mean force moved from 0.913 to 0.933 N, with the same verdict. With the earlier solver code that run repeats exactly. The 1200 runs were not computed again.

- **Date:** 2026-12-26. Done at the owner's request, as the follow-up of D2.
- **Rules:** `data/experiments/finger_collapse_v1.yaml`. The cause was looked for by exploration, so part of the rules was written after the first results; section 7 says which.
- **Evidence:** `reports/D3/finger_collapse.json` (one run, taken apart), `reports/D3/pinch_study.json` (all draws, all tasks).
- **Status:** cause found, criterion added, step set. **No patch is switched on.** The reference model is unchanged.

## 1. Main results

1. **The pressed index finger buckles, like a thin column under load.** The DIP joint moves one way and the PIP joint the other, and a small error grows almost threefold every 20 to 31 ms. With the measured, light finger values nothing slows this down any more.
2. **Three things in our setup turn that into a collapse:** the fingertip creeps sideways because MuJoCo's friction is soft; the controller reacts too slowly; and its optimizer leaves out small torques to save effort.
3. **With all three changed, force and posture are both right in 76 to 100 % of the runs,** depending on how strict the friction setting is. Before, it was 0 %.
4. **The posture criterion is in the task `pinch`, and the reference model fails it:** its index finger ends 40° off target. **So 7 of 8 tasks pass now, not 8.** The model did not get worse; the old criterion looked at force only.
5. **0.5 ms is small enough:** halving it again changes no verdict, and no angle by more than 0.52° in the six tasks without contact.

## 2. The cause

**The finger is unstable by itself.** With the muscle activations held constant, a small deviation grows:

| Moment of the recorded run | New values | Reference model |
|---|---|---|
| 0.70 s, before contact | 17.2 per second | 0.9 per second |
| 0.90 s, in contact | 33.6 per second | 0.7 per second |
| 0.95 s | 32.1 per second | 4.7 per second |
| 1.00 s | 49.5 per second | 3.2 per second |

- A rate of 33 per second means that an error grows by a factor of 2.7 every 30 ms.
- **What drives it** (0.95 s, along the weakest direction, N mm per rad; negative pushes the finger further off): muscles −21.6, contact −18.0, joint springs +11.4.
- The muscle part comes from the tendons: when a joint bends, the flexor tendon gains leverage and the extensor tendon loses it.
- **The reference model has the same weakness.** Its false armature and damping only slow it down so much that the controller keeps up.

**People's fingers do this too.** Sharma and Venkadesan (2022) recorded 33 such bucklings in 9 people pressing as hard as they could. The DIP joint was involved in 28, with the PIP joint moving the other way, and the time constant of 19 of these was below 45 ms. They conclude that people hold the finger by muscle stiffness, because nerves are too slow. Their people pressed at full strength, ours at 1 N, so only the pattern and the speed can be compared.

## 3. What turns it into a collapse

**One part changed at a time, recorded run** (largest error of MCP, PIP, DIP in the last 0.5 s):

| Change | Error | Posture |
|---|---|---|
| None (as in D2) | 24°, 53°, 37° | collapses |
| Exact joint torques instead of muscles, at every step | 9°, 4°, 0° | holds |
| Exact joint torques, every 10 ms | 46°, 61°, 62° | collapses |
| Half the pinch force | 11°, 6°, 6° | holds |
| Ten times the joint damping | 9°, 6°, 1° | holds |
| Friction coefficient 3 instead of 1 | 38°, 54°, 47° | collapses |

- So the muscles' paths and the target posture are not the problem. Holding the finger is a matter of reacting in time.

**Cause 1: the fingertip creeps.** MuJoCo has no true sticking friction. A fingertip pressed with 1 N and pushed sideways with 0.3 N should stay. It slides at 505 mm/s with the measured pulp and the default setting. A higher friction coefficient does not help; the setting `impratio` does:

| Friction setting | Creep |
|---|---|
| Default (pyramidal, impratio 1) | 505 mm/s |
| Elliptic, impratio 10 | 25 mm/s |
| Pyramidal, impratio 100 | 12 mm/s |
| Elliptic, impratio 100 | 2.5 mm/s |
| Elliptic, impratio 1000 | 0.25 mm/s |

**Cause 2: the controller is slow.** It updates every 10 ms, and the muscles need another 10 to 40 ms.

**Cause 3: the optimizer saves effort in the wrong place.** The PIP and DIP joints need only a few mN m. The weight on effort (`lambda` 0.001) made the optimizer miss that by 0.5 to 5.3 mN m in 7 of the first 9 draws. With 0.0001 it misses 0.1 to 0.8 mN m. In the other two draws the DIP joint was already straightening, and then the muscles could not bring it back with either weight.

## 4. Test on many bodies

Same draws as N3 (published spreads of strength and stiffness). "Fast controller" means an update every 2 ms and `lambda` 0.0001.

| Values and friction | Controller | Runs | Force met | **Force and posture met** |
|---|---|---|---|---|
| Reference model | task | 400 | 67 % | **0 %** |
| New values, default friction | D2 | 400 | 82 % | **0 %** |
| New values, elliptic 10 | D2 | 100 | 100 % | **91 %** |
| New values, pyramidal 100 | D2 | 100 | 99 % | **73 %** |
| New values, elliptic 100 | D2 | 100 | 100 % | **53 %** |
| New values, elliptic 1000 | D2 | 100 | 100 % | **47 %** |
| New values, default friction | fast | 30 | 67 % | **0 %** |
| New values, elliptic 10 | fast | 100 | 100 % | **100 %** |
| New values, pyramidal 100 | fast | 100 | 100 % | **100 %** |
| New values, elliptic 100 | fast | 100 | 100 % | **91 %** |
| New values, elliptic 1000 | fast | 100 | 100 % | **76 %** |

- **Creep is the first cause.** With the default friction no run holds, whatever the controller.
- **The controller is the second.** At the two strictest settings, it raises the share from 53 to 91 % and from 47 to 76 %.
- **Something is left at the strictest friction.** 24 of 100 runs miss the criterion there. Only 2 of them are more than 39° off; most drift by 20° to 25° at the DIP joint. This was not traced further.
- **A little creep helps.** The success falls as the friction gets stricter. A slowly creeping tip damps the buckling, so the 100 % at elliptic 10 are partly a gift of the numerics.
- Changing only the update rate held 3 of the first 9 draws, changing only `lambda` 6 of 9.

**Result by the rules:** elliptic 10 with the fast controller meets the rule (at least 90 %, and its neighbour within 10 points). The prediction written before these runs was that the posture holds in *every* setting with less creep. That did not come true at the strictest one. **So pinch is mostly solved, not fully.**

## 5. The step of 0.5 ms

- New patch `finger_timestep_v1`, used after `finger_dynamics_v2`. Optional and off.
- **0.5 ms against 0.25 ms:** at most 0.52° in the six tasks without contact (limit 2°), and the same verdict in all 8 tasks.
- With contact the angles differ more: 9.2° for the little finger in `power_grip_proxy`, and 24.8° in the collapsing pinch.
- **The integrator stays Euler.** Against a very fine reference (0.125 ms), Euler at 0.5 ms is off by at most 1.31° and `implicitfast` by at most 4.5° in three tasks.
- **A number of D2 in a new light:** the task's own controller makes the light finger beat at 353 rad/s at 1 ms, 162 at 0.5 ms and 95 at 0.25 ms. The beating is real; its speed was exaggerated by the step.

## 6. The posture criterion

- **Rule:** in the last 0.5 s, no target joint may be more than 20° (0.35 rad) from its target angle. This is a task definition, not physiology.
- **The limit was chosen when the recorded runs were known.** Any limit from 15° to 39° gives the same verdict for the recorded runs of D2. Over the draws the choice matters only at the strictest friction with the fast controller: 76 % at 15° or 20°, 92 % at 25°.
- **Older studies keep their numbers.** P8, N3, D1, D2 and the fixes report counted force only, and their scripts still do.
- **Why the reference model misses it:** the task's own controller lets the DIP joint drift. With the gentler controller of D2 the recorded reference run stays within 9°. The task was not changed to that controller.

## 7. What was not planned from the start

- **The three causes were found on the recorded run and the first 9 draws.** The share without these 9 draws is nearly the same (90 % and 75 % at the two strictest settings with the fast controller).
- **A first explanation was wrong.** In the recorded run, less creep and a 2 ms update held the posture within 3°. Over 9 draws it held only 3 times. That led to the third cause.
- **Muscle stiffness was tried and did not solve it.** Active muscle resists fast stretches (Cui et al. 2008; Hu et al. 2011), which MuJoCo's muscles leave out. Adding half, all or twice the published stiffness did not stop the collapse in the recorded run with the default friction. This was a rough test with fixed springs; the index intrinsic muscles were left out because their fibre lengths are placeholders.

## 8. Limits

- **The fast controller is a technical one.** It reacts within 2 ms without any delay. No person can do that, and it says nothing about how people control a pinch.
- **No source for the friction setting.** The real skin's creep under a sideways force was not looked up. The friction coefficient of 1 is MuJoCo's default.
- **One posture, one force** (1 N). Higher forces were not tried.
- The index intrinsic muscles have no lever at the DIP joint in this model, and there is no extensor hood.
- Of Sharma and Venkadesan's article, and of the two articles on muscle stiffness, only the first part of the page was read.

## 9. For the owner

- **Not switched on:** finger values, step, friction setting and fast controller are all optional. Recorded runs, N3 bands and the viewer are as before. Only the verdict of `pinch` changed.
- **Recommendation:** adopt the measured finger values with the 0.5 ms step, and give `pinch` the elliptic friction and the fast controller. All 7 other tasks pass with the new values. It means recording all runs and the N3 bands again, at about four times the computing steps.

## 10. Reproduction

```
.venv/Scripts/python.exe scripts/d3_finger_collapse.py
.venv/Scripts/python.exe scripts/d3_pinch_study.py
```

The first takes about 5 minutes with three processes, the second about 45. Finished pinch runs are kept in `build/d3` (not in git).

The full test suite has 438 tests, 19 of them new; ruff and mypy are clean. In the full run, one test of the live viewer failed on a timing check while the computer was busy (`test_godot_viewer_live_mode`, pause and reset). It passed in all 5 repeats, and D3 changed nothing in the live link or the viewer. The tests change no file.
